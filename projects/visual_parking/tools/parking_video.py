"""Encode only the ground-view JPEG sizes requested by connected clients."""
import math

import cv2
import numpy as np


VIDEO_TIERS = {'full': (600,88), 'normal': (320,45), 'wifi': (256,40), 'low': (192,32)}


def video_tier(query, low_bandwidth):
    requested = query.get('quality')
    if requested is None:
        return 'normal' if low_bandwidth else 'full'
    if len(requested)!=1 or requested[0] not in VIDEO_TIERS:
        raise ValueError('未知的视频清晰度')
    return requested[0]


def encode_ground_views(jpeg,support,origin_px,dimensions,tiers):
    tiers = tuple(dict.fromkeys(tiers))
    if not tiers:
        return {}
    pixels=cv2.imdecode(np.frombuffer(jpeg,np.uint8),cv2.IMREAD_COLOR)
    if pixels is None or pixels.shape!=(600,600,3):
        return {}
    # The workbench already encodes the native 600 px BEV. The browser draws
    # the calibrated blind area and vehicle over that same image.
    output={'full':jpeg} if 'full' in tiers else {}
    if len(tiers)==1 and output:
        return output
    pixels[~support]=0
    length,width=dimensions[:2]
    u,v=origin_px
    pixels[max(0,int(v-75*length)):math.ceil(v+75*length)+1,
           max(0,int(u-75*width)):math.ceil(u+75*width)+1]=0
    for tier in tiers:
        if tier=='full':
            continue
        size,quality=VIDEO_TIERS[tier]
        view=(pixels if size==600 else cv2.resize(pixels,(size,size),interpolation=cv2.INTER_AREA))
        ok,encoded=cv2.imencode('.jpg',view,[cv2.IMWRITE_JPEG_QUALITY,quality])
        if ok:
            output[tier]=encoded.tobytes()
    return output
