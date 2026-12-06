# CaDA Car

An investigation into autonomous control of a CaDA remote-controlled car chassis.

## Current status

The chassis has been opened and its control board photographed. The board is
marked `SY-C51001R-DL`; its antenna pad is marked `ANT`. A related FCC filing
for model `SY-C51001` lists operation from 2402 to 2480 MHz. This identifies a
likely radio family, but the control protocol and compatible transmitter have
not yet been confirmed.

The front steering mechanism uses a two-wire motor marked `F130-7120-38V`.
The rear drivetrain motor is marked `260SC-2482-38V`. The rated voltages of
both motors have not been verified. A crystal marked `12.000` is present on
the board. The possible `MX1616L` marking on a motor-driver IC also needs a
clearer identification.

## Project approach

1. Identify the board components, motor ratings, battery chemistry, and wiring.
2. Determine whether the original receiver can be controlled with a compatible
   transmitter or whether the control electronics need to be replaced.
3. Choose a microcontroller, motor drivers, and sensors only after those
   electrical details are known.
4. Implement and test autonomous behaviors on the chassis.

The firmware platform and autonomous behaviors have not been selected yet.

## Safety and assumptions

- Do not infer the motor or board voltage from the `38V` marking alone.
- Do not connect a new controller or battery to the board until its pinout,
  voltage, and current requirements are established.
- A 2.4 GHz label identifies a frequency band, not a compatible protocol.
- Bluetooth support has not been confirmed for this board.

## References

- [FCC filing for SY-C51001](https://fccid.io/2AAFASY-C51001)
- [CaDA C51001 user manual listing](https://www.cleancss.com/user-manuals/2AAFA/SY-C51001)

No software license has been selected yet.
