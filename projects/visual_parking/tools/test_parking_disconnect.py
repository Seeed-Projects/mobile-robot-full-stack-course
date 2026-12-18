import threading

import pytest
from parking_dashboard import Data
from test_parking_drive import rig


def test_heartbeat_during_blocked_control_then_explicit_resume(rig):
    drive, clock, wheel, _, requests = rig
    clock.now += 2.04
    errors = []
    done = threading.Event()

    def beat():
        try:
            drive.action('heartbeat', {'session':'test'})
        except Exception as exc:
            errors.append(exc)
        finally:
            done.set()

    with drive.lock:
        worker = threading.Thread(target=beat, daemon=True)
        worker.start()
        assert done.wait(.4), "heartbeat blocked on the drive loop"
    worker.join()
    assert not errors
    drive.tick()
    assert drive.phase == 'paused'
    assert not any(path == 'drive/command' for path, _ in requests)
    assert requests[-1][0] == 'drive/stop'
    clock.now += .1
    drive.tick()
    assert drive.phase == 'paused'
    drive.action('resume', {'session':'test', 'confirm_clear':True})
    drive.tick()
    assert requests[-1][1]['linear'] < 0


def test_other_session_cannot_extend_lease(rig):
    drive, clock, *_ = rig
    initial = drive.last_ping
    clock.now += .5
    with pytest.raises(ValueError):
        drive.action('heartbeat', {'session':'other'})
    assert drive.last_ping == initial


def test_query_reads_running_plan_without_running_the_planner(rig):
    drive = rig[0]
    data = Data.__new__(Data)
    data.drive = drive
    result = data.start_readiness(plan_id='plan-a')
    assert result['drive']['task']['run_id'] == drive.task['run_id']
    assert result['route_status'] == 'executing'
    assert not result['can_start']
    assert drive.active_preview('plan-a') == drive.run_record['preview']
    assert drive.active_preview('wrong') is None


def test_stores_cause_before_stop_cleanup(rig):
    drive, _, _, chassis, _ = rig
    chassis.update(emergency_stop=True, encoder_stop_reason='本轮未收到左轮编码器位置反馈')
    with pytest.raises(ValueError, match='第 1 段.*左轮') as err:
        drive.tick()
    drive.finish('fault', str(err.value))
    record = drive.runs[0]
    assert record['first_fault']['reason'] == chassis['encoder_stop_reason']
    assert record['terminal']['phase'] == 'fault'



def test_one_confirmation_after_reconnect_while_already_paused(rig):
    drive, clock, _, _, requests = rig
    clock.now += 2.04
    drive.tick()
    assert drive.phase == 'paused'
    drive.action('heartbeat', {'session':'test'})
    drive.action('resume', {'session':'test', 'confirm_clear':True})
    drive.tick()
    assert requests[-1][0] == 'drive/command'
    assert requests[-1][1]['linear'] < 0
