from pymodbus.client import ModbusSerialClient

client = ModbusSerialClient(
    port="/dev/ttyUSB0",
    baudrate=4800,
    bytesize=8,
    parity="N",
    stopbits=1,
    timeout=2,
)

try:
    if not client.connect():
        print("Could not connect to the sensor.")
    else:
        result = client.read_holding_registers(
            address=0,
            count=4,
            device_id=1,
        )

        if result.isError():
            print(f"Modbus error: {result}")
        else:
            values = result.registers
            print("Raw registers:", values)
            print(f"Moisture: {values[0] / 10:.1f}%")
            print(f"Temperature: {values[1] / 10:.1f} ┬░C")
            print(f"EC raw value: {values[2]}")
            print(f"pH: {values[3] / 10:.1f}")
finally:
    client.close()

