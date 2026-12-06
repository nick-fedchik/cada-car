# Hardware notes

These notes distinguish direct observations from hypotheses. Update them when
component markings or measurements are confirmed.

## Observed

| Item | Observation |
| --- | --- |
| Control board | Silkscreen reads `SY-C51001R-DL`. |
| Radio | Chassis label says 2.4 GHz. Board has an `ANT` pad with a wire antenna. |
| Crystal | Metal can marked `12.000` is present. This is a reference-frequency component, not the 2.4 GHz carrier itself. |
| Steering | Yellow and white wires run to a two-wire motor that turns the front wheels. |
| Steering motor | Marking read as `F130-7120-38V`; rated voltage remains unverified. |
| Propulsion motor | Rear motor drives the wheels; marking read as `260SC-2482-38V`. Rated voltage remains unverified. |

## Tentative identifications

- The board appears related to the CaDA/Doubleeagle `SY-C51001` radio family.
  The FCC filing for model `SY-C51001` lists 2402–2480 MHz, but it does not
  document the packet protocol or establish compatibility with a specific
  replacement transmitter.
- One IC marking may be `MX1616L`, possibly a brushed-motor H-bridge driver.
  Confirm the marking and package before relying on a datasheet.
- The steering actuator appears to be a brushed DC motor rather than a
  conventional position-feedback servo. Verify whether the mechanism has
  end-stops or another form of position feedback.

## Unknowns to resolve

- Exact battery chemistry, nominal voltage, and charge limits.
- Exact voltage/current ratings for both motors.
- IC identities, pinouts, and which outputs drive steering and propulsion.
- Whether a compatible `SY-C51001` transmitter is available.
- Whether the receiver protocol can be reused or the control board should be
  replaced.
- Whether this board supports Bluetooth; no support has been confirmed.

## References

- [FCC filing for SY-C51001](https://fccid.io/2AAFASY-C51001)
- [CaDA C51001 user manual listing](https://www.cleancss.com/user-manuals/2AAFA/SY-C51001)
