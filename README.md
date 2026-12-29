# SOL_Code-RevA

Firmware and hardware for a DIY soldering station with two independent channels for JBC irons.

| Folder | Content |
|---|---|
| `SolderStation_simple/` | Arduino firmware (ATmega328P) |
| `solderstation_RevB/` | EAGLE project: schematic, board and manufacturing data |

> **Warning:** The board carries 230 V mains voltage. Only build and open it if you know how to work safely with mains.

## Hardware (`solderstation_RevB`)

Two-layer board, 100 x 100 mm, drawn in EAGLE 9. Both channels have their own microcontroller and are built identically; they share the power supply and the zero crossing detection.

- **Controller:** ATmega328P, 16 MHz, 5 V (one per channel)
- **Temperature:** MAX6675 for the K-type thermocouple in the tip. A note in the schematic still says MAX31855; the part placed and the firmware use the MAX6675.
- **Heater switch:** two NTP5864N MOSFETs per channel, driven by a VOM1271 optocoupler, switched at the zero crossing
- **Heater supply:** external transformer, 2 x 12 V AC, 300 VA, windings connected in series; one fuse per channel
- **Logic supply:** IRM-05 module, 230 V AC to 5 V DC
- **Zero crossing detection:** diode bridge and 4N35 optocoupler
- **Connectors per channel:** iron, I2C LCD (16x2), rotary encoder with push button, ISP, reset, UART, spare pins

### Pin assignment (same for both channels)

| Arduino pin | AVR pin | Function |
|---|---|---|
| D2 | PD2 | Zero crossing |
| D3 | PD3 | Encoder push button |
| D5 | PD5 | Heater |
| D6 | PD6 | Iron in stand (active low) |
| D7 | PD7 | Tool change contact (active low), spare pin header P33 / P36, pin 1 |
| D10 | PB2 | MAX6675 chip select |
| D12 | PB4 | MAX6675 data (MISO) |
| D13 | PB5 | MAX6675 clock |
| A1 / A2 | PC1 / PC2 | Encoder A / B |
| A4 / A5 | PC4 / PC5 | LCD SDA / SCL |

### Files

| File | Content |
|---|---|
| `JBC_doppleUnit_RevB.sch` / `.brd` | Schematic and board |
| `JBC_doppleUnit_RevB.pdf` | Schematic as PDF |
| `JBC_doppleUnit.dru` | Design rules |
| `outputs/`, `JBC_doppleUnit_RevB_2018-06-19.zip` | Gerber and drill files from 2018-06-19 |
| `JBC_doppleUnit_RevB_2018-06-13.zip` | Older Gerber files from 2018-06-13 |
| `JBC_doppleUnit_RevB.cmp`, `.sol`, `.plc`, ... | Gerber files in the old EAGLE naming |

The Gerber files are older than the board file (last changed 2019-03-18). The routing has not changed since the board version saved on 2018-06-19; the temperature sensor was changed from MAX31855K to MAX6675 in the same footprint. To be safe, export the Gerber files again before ordering boards.

Open points noted in the schematic: larger connector for the JBC irons, smaller connector for the transformer.

## Firmware (`SolderStation_simple`)

1. Install `SolderStation_simple/Arduino-LiquidCrystal-I2C.zip` in the Arduino IDE (Sketch > Include Library > Add .ZIP Library).
2. Set the I2C address of your LCD in `SolderStation_simple.ino` (`0x27` or `0x3F`).
3. Flash each of the two controllers separately.

### Operation

- **Turn:** set temperature in steps of 5 °C, up to 400 °C
- **Short push:** heater on (stored temperature) / off
- **Long push (about 1 s) while heating:** store the current set temperature and switch off
- **Iron in stand:** temperature drops to 180 °C
- **Sleep:** heater switches off after 10 minutes without use
- **Tool change:** while the contact on D7 is closed to GND the heater is off. About 0.5 s after it opens and a tip is detected, the station heats up to the previous temperature again **automatically**. The display shows that temperature during the change; a push sets it to 0 (stay off) or back to the stored temperature, turning has no effect.
- **Errors:** `OvrHeat!` above 420 °C, `No Tool` if no tip is detected, `Sensor Error` if the tip stays below 100 °C for 5 s while heating (restart required), `No Mains Signal` if the zero crossing signal is missing; the heater is switched off

## Branches

- `master`: latest version, tool change detection via digital pin D7 (developed in `ToolChangeDetection_Pin`)
- `ToolChangeDetection`: alternative using the analog comparator, requires a hardware modification
