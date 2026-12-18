"""Reacquire a tape target without blocking fresh local observations."""
import threading
import time
from math import dist

import cv2
import numpy as np

from ground_scene import PPM, local as body_point

from automatic_parking.slot_search import prefer_global_slot, refresh_corner_evidence, search_tape_slots


def same_pair(first, second):
    return any(max(dist(a, b) for a, b in zip(first, order)) <= .035
               for order in (second, second[::-1]))


def adjacent_edge_seed(tape, depth):
    """Try the other arm of the observed L as the two-corner baseline."""
    index, = tape['observed_corner_indices']
    corners = np.asarray(tape['corners_px'], dtype=float)
    first = corners[index]
    inward = corners[1-index] - first
    axis = (corners[1] - corners[0]) / np.linalg.norm(inward)
    second = first + np.array([-axis[1], axis[0]]) * tape['mouth_side'] * depth * PPM
    delta = second - first
    if delta[np.argmax(np.abs(delta))] < 0:
        first, second = second, first
        delta = -delta
    normal = np.array([-delta[1], delta[0]])
    return dict(corners_px=[first.tolist(), second.tolist()], mouth_side=1 if normal @ inward > 0 else -1)


def stopped_search_window(frame, plan, task, phase, captured):
    """Return a search area only for the still-selected target during a visual hold.

    An older frame can seed a search. All returned tape still has to pass tests on
    the new exposure, local registration, and the controller's multi-frame check.
    """
    if (not frame or not plan or not task or phase!='paused' or task.get('mode')!='vision_supervised'
            or not task.get('vision_hold') or not 0<captured-frame['captured']<=.65
            or task.get('plan_id')!=plan['plan_id'] or frame.get('ground_epoch')!=task.get('ground_epoch')
            or frame.get('wheel_stream')!=task.get('stream') or not frame.get('ground_pose')):
        return None
    observation=frame.get('observations',{}).get(plan['plan_id'],{})
    if observation.get('source') in ('visual','reacquired') and len(observation.get('corners',()))>=2:
        return None
    u,v=frame['body_origin_px']
    physical=[body_point(p,frame['ground_pose']) for p in plan['corners']]
    x=[u-PPM*y for _,y in physical]; y=[v-PPM*x for x,_ in physical]
    # Up to ~one-quarter metre of translation and the change of corner position
    # under rotation. Geometry/identity bounds in observe_bay remain unchanged.
    pad=round(.32*PPM)
    return (plan['plan_id'],int(min(x))-pad,int(min(y))-pad,int(max(x))+pad+1,int(max(y))+pad+1)


def window_support(support, window):
    _,left,top,right,bottom=window
    mask=np.zeros_like(support)
    h,w=mask.shape
    left,right=max(0,left),min(w,right)
    top,bottom=max(0,top),min(h,bottom)
    if right>left and bottom>top:
        mask[top:bottom,left:right]=support[top:bottom,left:right]
    return mask


class TapeReacquirer:
    def __init__(self, shutdown, search=search_tape_slots, verify=refresh_corner_evidence,
                 prefer=prefer_global_slot, search_intervals=(.12,.12), *, idle_search=None, idle_verify=None):
        self.shutdown = shutdown
        self.search = search
        self.verify = verify
        self.idle_search = idle_search or search
        self.idle_verify = idle_verify or verify
        self.prefer = prefer
        self.search_intervals = search_intervals
        self.changed = threading.Condition()
        self.job = self.hint = self.active = None
        self.pending_pair = None
        self.next_search = 0.

    def current(self, image, support, previous, source, seq, captured, length, width,
                search_window=None, *, expected_depth_m=None, idle_epoch=None, verify_pair=None):
        # Local evidence always comes from THIS image and includes the two arms
        # of every reported L. A full-image result only seeds the next lookup.
        sizing=dict(expected_width_m=width,expected_depth_m=expected_depth_m)
        idle = idle_epoch is not None and not search_window
        verify = self.idle_verify if idle else self.verify
        local = verify(image, support, previous, **sizing)
        search_key=(source,search_window[0]) if search_window else source
        if (search_window or idle_epoch is None or verify_pair is None
                or (local and len(local['observed_corner_indices']) != 1)):
            self.pending_pair = None
            verify_pair = None
        pair_key = source, idle_epoch
        pending = self.pending_pair
        if pending:
            key, previous_seq, stamp, seed, points = pending
            if key != pair_key or not 0 <= captured-stamp <= .5 or seq < previous_seq:
                self.pending_pair = None
            elif seq > previous_seq and captured > stamp:
                self.pending_pair = None
                tracked = verify(image, support, seed, **sizing)
                measured = (verify_pair(tracked) if tracked and len(tracked['observed_corner_indices']) == 2
                            else None)
                if measured and same_pair(points, measured):
                    return tracked
        if not search_window and local and local.get("size_evidence",{}).get("consistent"):
            with self.changed:
                self.job = self.hint = None
            return local
        with self.changed:
            hint = self.hint
            if hint and (hint[0]!=search_key or not 0<=captured-hint[2]<=1.5):
                self.hint = hint = None
            if hint and hint[1]<seq:
                self.hint = None
            else:
                hint = None
        if hint:
            fresh = verify(image, window_support(support,search_window) if search_window else support,
                           hint[3], **sizing)
            # A local pair can be stuck to the wrong floor marks after turning.
            # During a stop, a pair remeasured in the selected physical area can
            # seed a new track. It confers neither motion permission nor a new plan.
            if verify_pair and local and fresh and len(fresh['observed_corner_indices']) == 2:
                points = verify_pair(fresh)
                if points:
                    self.pending_pair = pair_key, seq, captured, fresh, points
            else:
                local = (fresh if search_window and fresh and len(fresh['observed_corner_indices'])==2
                         and not fresh.get("size_evidence",{}).get("conflict",False)
                         else self.prefer(local, fresh))
            if local and local.get("size_evidence",{}).get("consistent"):
                return local
        if (verify_pair and local and len(local['observed_corner_indices']) == 1
                and self.pending_pair is None and expected_depth_m is not None
                and abs(expected_depth_m - width) <= .02):
            # A square bay can present either arm of the same observed L.
            # Probe the adjacent edge locally instead of waiting for a global search.
            for probe_depth in (expected_depth_m, .94 * expected_depth_m):
                alternate = verify(image, support, adjacent_edge_seed(local, probe_depth), **sizing)
                points = (verify_pair(alternate) if alternate and len(alternate['observed_corner_indices']) == 2
                          else None)
                if points:
                    self.pending_pair = pair_key, seq, captured, alternate, points
                    break
        if self.pending_pair is not None:
            return local
        with self.changed:
            # Keep at most one request. New frames replace a waiting request.
            # During a scan the newest result must be checked before scanning
            # again. An old camera instance may never seed a new one.
            now=time.monotonic()
            lost=previous is not None and local is None
            if self.active!=search_key and (lost or now>=self.next_search):
                scan_mask=window_support(support,search_window) if search_window else support
                paired=bool(local and len(local['observed_corner_indices'])==2)
                search = self.idle_search if idle else self.search
                self.job=(search_key,seq,captured,image,scan_mask,length,width,expected_depth_m,
                          self.search_intervals[paired],search)
                self.changed.notify()
        return local

    def run(self):
        while not self.shutdown.is_set():
            with self.changed:
                self.changed.wait_for(lambda:self.job is not None or self.shutdown.is_set(),.3)
                if self.job is None or self.shutdown.is_set():
                    continue
                source,seq,captured,image,support,length,width,depth,interval,search=self.job
                self.job=None
                self.active=source
            try:
                proposal=search(image,support,body_length_m=length,expected_width_m=width,
                                expected_depth_m=depth)
            except (ValueError, TypeError, ArithmeticError, cv2.error):
                proposal=None
            finally:
                with self.changed:
                    self.active=None
                    self.next_search=time.monotonic()+interval
            if proposal is not None:
                with self.changed:
                    self.hint=(source,seq,captured,proposal)
