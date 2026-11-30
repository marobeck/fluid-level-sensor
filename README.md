# Fluid Level Sensor

Reads fluid level using a capacative fluid level sensor through two MCUs:

## Reader

An **Arduino Pro Mini atmega328** reads the capacitance of the sensor.

## Logger

Capacitance is recieved and interpretted by a **Teensy 4.1** logger. This writes water level data directly to a MicroSD card for persistant long term storage.