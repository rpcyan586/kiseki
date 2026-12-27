# 3i. Other settings

This page describes the top-level nodes that the other pages of the
chapter do not: `emergency-stop`, `gcode-offset`, `exclude-object`,
`gcode-macro`, `accelerometer` with `resonance-test`, `stepper-mirror` and `plugin`.
Every one of them is optional, and most printers start without any.

## An emergency stop button

```kdl
emergency-stop "knob" input="main:EXP1.3" trigger="high" pull="up"
```

This makes a push button wired to a board an
[emergency stop](06-running-kiseki.md#faults-and-the-emergency-stop). The stop
button of a display panel is one, if you know which pin of the EXP
header it uses. You can write several, each with its own name.

`input` is the board and the pin, written as for an
[endstop](13c-endstops-and-switch-probes.md). `trigger` is the level of
the pin while the button is pressed:

| button, wired between the pin and GND | write |
|---|---|
| opens when pressed (normally closed) | `trigger="high" pull="up"` |
| closes when pressed (normally open) | `trigger="low" pull="up"` |

If you choose the button, choose a normally closed one. A broken wire or
a loose plug then stops the printer, and you find out. With a normally
open button, a broken wire leaves a button that does nothing.

The board watches the button itself, so its own motors and heaters stop
even when the computer that runs Kiseki has crashed. The other boards are
stopped by the computer. If it is not running, they stop when their
[host-loss timeout](03e-devices-and-links.md) ends, unless you have
turned it off.

To print again, release the button and choose **Recover**, or run
`ks recover`. While the button is pressed the printer refuses to recover.

The button works from the moment the printer has connected. A board that
lost power or was reset watches it again after a **Recover**. It does not
switch off the power: keep the mains switch within reach.

## Live G-code offset

```kdl
gcode-offset { max-change 0.5; }
```

`max-change` is the largest change, in mm, that one `SET_GCODE_OFFSET`
or `ks offset` may make to one axis. The default is 0.5 mm, which holds
without the node.

## Excluding an object

```kdl
exclude-object { retraction-correction #true; }
```

When a print skips an
[excluded object](14b-supported-gcode.md#object-labels-and-excluding-an-object),
Kiseki replays the file's retractions around the skipped part, so that
the filament ends up retracted or not, as the file expects. This is the
default, with or without the node.

`retraction-correction #false` turns the replay off for the retractions
inside the skipped object. Leave it on unless the replay misbehaves with
your slicer's output. Without it, a missing unretraction under-extrudes
the start of the next object, a missing retraction oozes during the
travel, and a mismatch repeated on every layer can move the filament a
little further each time until the print fails.

## Macros

```kdl
gcode-macro "PARK" {
    description "Lift the nozzle and move it to the back left corner"
    gcode """
        G91
        G1 Z10 F600
        G90
        G1 X10 Y200 F6000
        """
}
```

A `gcode-macro` defines a G-code command of your own. Its name is in
upper case, and its body is G-code with expressions, variables and
control lines. Kiseki checks every macro when the config loads, so a
misspelt command or a wrong parameter in a body is an error of the
config. Chapter 12, [Macros](12-macros.md), explains them in full.

A long body can live in a file of its own, with
`gcode file="park.gcode"`, relative to the config file.

## Accelerometer and resonance test

```kdl
spi-bus "accel" from="tool:SPI2-BUS"
accelerometer "toolhead" from="tool:ADXL345" bus="accel"
resonance-test {
    accel "toolhead" axes="x y"
    max-accel 6000
}
```

An accelerometer lets Kiseki measure the frequencies that input shaping
needs. `accelerometer` names the sensor, and `resonance-test` says which
sensor measures which axis and bounds the test. They are described in
[Accelerometer](13e-accelerometer.md#setting-it-up).

## Mirror pins for a logic analyser

```kdl
stepper-mirror {
    stepper "stepper-x" step="main:EXP1.4" dir="main:EXP1.5"
}
```

`stepper-mirror` copies the STEP and DIR signals of steppers to spare
header pins, where a logic analyser can record them. It is a tool for
examining step timing, and a printer does not need it. The pins a mirror
may use depend on the board; "Analyser mirror pins" in
[`docs/config.md`](../config.md) gives the rules.

## Plugins

```kdl
plugin "shaketune" path="~/kiseki-plugins/shaketune" {
    results-to-keep 20
}
```

A `plugin` node names a plugin's directory and sets the options that the
plugin declares. Kiseki reads the plugin's description, checks the config
and the macros against it, and starts the plugin's program. A plugin can
move the machine and runs as the same user as Kiseki, with all of Kiseki's
environment variables, so install only one that you trust. Plugins written
in Python do not run yet. Plugin programs and motion stages run on Linux
only.

Some plugins also contain a motion stage, a library that corrects the
position of a motor while the printer prints. It runs inside Kiseki itself,
so a crash in it ends Kiseki and stops the print.

`ks-printer check` says for each plugin whether its program can be started
and whether the libraries of its motion stages are there.
A program that stops by itself is started again, up to five times within
10 minutes. After that, correct what the event log reports and reload the
config. [Writing a plugin](15-writing-a-plugin.md) shows how to make one,
and "Plugins" in [`docs/config.md`](../config.md#plugins) has every detail
of the files.
