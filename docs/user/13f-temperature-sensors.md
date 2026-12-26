# 13f. Temperature sensors

Kiseki reads thermistors and PT1000 sensors on the analogue inputs of the
printer's boards, and PT100 and PT1000 sensors through a MAX31865 converter
chip. A sensor either belongs to a heater, which cannot run
without one, or stands alone and only measures: a chamber, an electronics
bay, a motor.

## What you need

A thermistor or a PT1000 on an input that the board file lists as a
`thermistor`, of which a board reports at most its first four; or a PT100 or
PT1000 on a MAX31865 ([below](#a-pt100-or-pt1000-on-a-max31865)).
Thermocouples are not supported, and neither is the temperature of a
board's own chip.

## A heater's sensor

The heater names its sensor and says what type it is:

```kdl
heater "hotend" output="main:HE0" sensor="main:TH0" {
    sensor-type "ntc-100k-3950"
    min-temp 0
    max-temp 275
    max-target 260
    control "bang-bang" { hysteresis 2; }
}
```

A reading below `min-temp` counts as a broken sensor, and one at
`max-temp` shuts the heater down. The heater's other settings are in
[Heaters](03g-heaters-fans-and-lights.md#heaters).

> **Warning:** The sensor type decides what temperature a heater really
> reaches. With the wrong one a hotend can be hotter than it reads, so
> check the first heating against a thermometer.

## A sensor of its own

```kdl
temperature-sensor "bay" sensor="main:T2" { sensor-type "ntc-100k-3950"; }
```

It is shown beside the heaters, a macro can read it as
`printer.sensors.bay.temp`, and a fan can keep it cool with
[`cool`](03g-heaters-fans-and-lights.md#fans). `min-temp` and `max-temp`
bound the readings that are believed, −20 and 150 °C by default.

## Sensor types

`sensor-type` is one of these names, or a model with numbers of your own:

| `sensor-type` | sensor |
|---|---|
| `"ntc-100k-3950"` | The common 100 kΩ thermistor with a beta of 3950. |
| `"epcos-b57560g104f"` | EPCOS (TDK) B57560G104F, 100 kΩ. |
| `"semitec-104nt-4-r025h42g"` | Semitec 104NT-4-R025H42G. |
| `"semitec-104nt-4-r025h43g"` | Semitec 104NT-4-R025H43G. |
| `"pt1000"` | A PT1000, straight on the input or on a MAX31865. |
| `"pt100"` | A PT100 on a MAX31865. |
| `"beta" r25=100000 beta=3950` | A thermistor of which you know the resistance at 25 °C and the beta. |
| `"steinhart-hart" a= b= c=` | A thermistor of which you know the three coefficients. |
| `"points" { ... }` | Any sensor of which you know three temperatures and resistances. |

For a sensor that is not in the list, take three points from its data
sheet, one of them near the highest temperature you use:

```kdl
sensor-type "points" {
    point 25 110000     // °C, ohms
    point 100 7008
    point 220 435
}
```

A beta model, `ntc-100k-3950` included, is exact only near room
temperature and can be several degrees off at printing temperature. The
config check says so. Above the highest of your points the readings are
extrapolated, and the check warns about a `max-temp` up there.

For a PT1000, some boards have a jumper that changes the input's pull-up
resistor. State its position in the config with
[`jumper`](03e-devices-and-links.md#jumpers), or the readings are wrong.

## A PT100 or PT1000 on a MAX31865

Some toolhead boards, the BTT EBB36 and the Mellow SHT36 V3 among them, have
a MAX31865 for a platinum sensor. Declare the bus it is on and the
converter, then name the converter as the sensor:

```kdl
spi-bus "rtd" from="tool:SPI1-BUS"
rtd "nozzle" from="tool:PT100" bus="rtd" { wires 2; }
heater "hotend" output="tool:HE0" sensor="nozzle" {
    sensor-type "pt100"
    min-temp 0
    max-temp 300
    max-target 285
    control "bang-bang" { hysteresis 2; }
}
```

`wires` is how the sensor is connected: 2, 3 or 4. The switches or jumpers
beside the chip must be set for the same number. If your mains is 60 Hz, add
`mains-hz 60`.

A module works on any board with four free pins. Name its chip select pin
and the reference resistor printed on it, `430` for most PT100 modules and
`4300` for PT1000 ones:

```kdl
spi-bus "rtd" sck="main:SPI.8" miso="main:SPI.7" mosi="main:SPI.2"
rtd "chamber-rtd" kind="max31865" cs="main:SPI.3" bus="rtd" { wires 3; reference-ohm 430; }
temperature-sensor "chamber" sensor="chamber-rtd" { sensor-type "pt100"; }
```

* The converter needs a new firmware image. So does using another
  thermistor of the same board later, or no longer using one.
* A converter feeds one heater or one temperature sensor, as a thermistor
  input does.
* A board with a converter reports four temperatures, counting only the
  thermistors the config uses.
* The pins must not be shared with the driver of a motor in use. The driver
  sockets of a mainboard often share one SPI bus: use other pins.

## Commands

| command | what it does |
|---|---|
| `ks temps`, `M105` | Shows every heater and sensor. |
| `TEMPERATURE_WAIT SENSOR=<name> MINIMUM=<°C>` | Waits until a sensor is at least this warm, for example to soak a chamber. `MAXIMUM=` waits for it to cool. |

The [temperature chart](07-web-interface.md#heaters-and-fans) on the web
interface shows heaters and sensors together.

## When something goes wrong

| what you see | what to do |
|---|---|
| A cold printer does not read room temperature | The `sensor-type` is wrong, or a pull-up jumper is not as the config says. Do not heat until it reads right. |
| A sensor without a heater shows no temperature, with a warning | It is unplugged, shorted or outside `min-temp` and `max-temp`. The printer goes on. |
| A fault that names a heater's sensor | It read open or shorted, jumped, or stopped changing. Every heater is off. Check the wire where it bends, then `ks recover`. |
| The temperature jumps when a motor or fan runs | Check the sensor's wires and connector, and keep them away from motor wires. |
| The first layer or the extrusion suggests the wrong temperature | Compare with a thermometer in the hotend, and choose another `sensor-type` or `"points"`. |
