from amr_cell.monitor_rules import (Dedup, battery_level, decode_faults, dedup_key, hint_for,
                                   rosout_wanted)


def test_decode_faults():
    assert decode_faults(0) == []
    assert decode_faults(8 | 4) == ['IMU', 'CAN del brazo']
    assert decode_faults(128) == ['botón de paro']


def test_rosout_filter_and_hints():
    assert rosout_wanted('arm_server', 30, 'PickObject_Result: algo')
    assert not rosout_wanted('amr_mqtt_bridge', 30, "fallas MCU: ['imu']")   # lo cuenta MCU
    assert rosout_wanted('optix_bridge', 20, 'Nav2 -> UR3 (1.00, 2.00, 90°)')
    assert not rosout_wanted('controller_server', 20, 'algo informativo')
    assert rosout_wanted('bt_navigator', 20, 'Goal succeeded')
    assert 'arm/calibrate' in hint_for('brazo sin calibrar en este arranque')
    assert 'ncs_server_docker' in hint_for('sin el servicio detect_object (¿perception?)')
    assert hint_for('cualquier otra cosa') is None


def test_dedup_and_battery():
    d = Dedup(window=15.0)
    assert d.fresh('a', 0.0) and not d.fresh('a', 10.0) and d.fresh('a', 16.0)
    assert d.fresh('b', 10.0)
    assert battery_level(24.0) == 'OK' and battery_level(20.5) == 'BAJA'
    assert battery_level(19.5) == 'CRITICA' and battery_level(float('nan')) == 'SIN_DATO'


def test_numbers_do_not_break_dedup():
    a = dedup_key('controller_server', 'Control loop missed its desired rate of 20.0000 Hz. '
                                       'Current loop rate is 15.8661 Hz.')
    b = dedup_key('controller_server', 'Control loop missed its desired rate of 20.0000 Hz. '
                                       'Current loop rate is 18.1551 Hz.')
    assert a == b
    assert rosout_wanted('collision_monitor', 20, 'Robot to approach for 1.000000 seconds')
    assert 'más lejos' in hint_for('Failed to make progress')
