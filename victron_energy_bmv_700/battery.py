"""Convert VE.Direct values into ROS BatteryState fields."""
import math


def populate(message, fields, design_capacity):
    nan = float('nan')
    message.voltage = nan
    message.current = nan
    message.temperature = nan
    message.percentage = nan
    message.charge = nan
    message.capacity = nan
    message.design_capacity = design_capacity
    message.serial_number = fields.get('SER#', '')
    message.present = True
    message.power_supply_status = message.POWER_SUPPLY_STATUS_UNKNOWN
    message.power_supply_health = message.POWER_SUPPLY_HEALTH_UNKNOWN
    message.power_supply_technology = message.POWER_SUPPLY_TECHNOLOGY_UNKNOWN
    for key, attr, divisor in (('V', 'voltage', 1000.0), ('I', 'current', 1000.0), ('SOC', 'percentage', 1000.0), ('T', 'temperature', 1.0)):
        try:
            value = float(fields[key]) / divisor
            if math.isfinite(value) and (key != 'SOC' or 0 <= value <= 1):
                setattr(message, attr, value)
        except (KeyError, ValueError, OverflowError):
            pass
    alarm = fields.get('Alarm')
    if alarm == 'OFF':
        message.power_supply_health = message.POWER_SUPPLY_HEALTH_GOOD
    elif alarm == 'ON':
        try:
            reason = int(fields['AR'])
            # A single health value cannot express simultaneous causes.
            matches = [health for bit, health in (
                (2, message.POWER_SUPPLY_HEALTH_OVERVOLTAGE),
                (32, message.POWER_SUPPLY_HEALTH_COLD),
                (64, message.POWER_SUPPLY_HEALTH_OVERHEAT),
            ) if reason & bit]
            if len(matches) == 1 and reason & ~(2 | 32 | 64) == 0:
                message.power_supply_health = matches[0]
        except (KeyError, ValueError):
            pass
    return message
