import math

from sensor_msgs.msg import BatteryState
from victron_energy_bmv_700.battery import populate


def test_values_and_unmeasured_fields():
    msg = populate(BatteryState(), {'V': '12800', 'I': '-3500', 'SOC': '1000', 'PID': '0x203', 'Alarm': 'OFF'}, 50.0)
    assert msg.voltage == 12.8 or abs(msg.voltage - 12.8) < 1e-5
    assert msg.current == -3.5 and msg.percentage == 1.0
    assert msg.design_capacity == 50.0 and msg.serial_number == ''
    assert math.isnan(msg.capacity) and math.isnan(msg.charge) and math.isnan(msg.temperature)
    assert msg.power_supply_health == BatteryState.POWER_SUPPLY_HEALTH_GOOD


def test_alarm_and_invalid_values():
    msg = populate(BatteryState(), {'SOC': '1001', 'V': 'nan', 'Alarm': 'ON', 'AR': '34', 'SER#': 'abc'}, 100.0)
    assert math.isnan(msg.voltage) and math.isnan(msg.percentage)
    assert msg.serial_number == 'abc'
    assert msg.power_supply_health == BatteryState.POWER_SUPPLY_HEALTH_UNKNOWN
    msg = populate(BatteryState(), {'Alarm': 'ON', 'AR': '2'}, 100.0)
    assert msg.power_supply_health == BatteryState.POWER_SUPPLY_HEALTH_OVERVOLTAGE
