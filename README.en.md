# LiteBeam Automatic Wireless Bridge Alignment

[中文](README.md) · English

## Project goal

Use a two-axis gimbal to help a wireless bridge quickly find its strongest signal direction after relocation, then establish and hold the antenna's alignment centre.

The project is intended for portable outdoor deployment and kilometre-scale point-to-point links. It uses portable power and can run without internet access after the software is prepared. Actual range, link performance and optimal direction still need outdoor validation.

![LiteBeam mounted on a two-axis servo gimbal](docs/images/gimbal.jpg)

*The mobile bridge is attached to the two-axis gimbal and tripod.*

## Equipment

| Equipment | Quantity | Purpose |
| --- | --- | --- |
| Ubiquiti airMAX LiteBeam 5AC wireless bridge | 2 | One fixed peer and one mobile bridge on the gimbal. Previous tests recorded LiteBeam 5AC. The Gen2 model is LBE-5AC-Gen2; check the device label for the exact version. |
| Feetech ST-3215-C018 bus servo | 2 | Horizontal and tilt axes, configured as IDs 1 and 2 in previous tests. |
| Feetech servo debug board / USB-to-serial interface | 1 set | Connects the laptop to the servo bus. The FD utility is used for initial setup. |
| Two-axis gimbal bracket, bridge mount and tripod | 1 set | Supports the bridge and provides pan and tilt movement. |
| Portable power supply with simultaneous 12 V and 24 V outputs | As needed | Powers the mobile servos and bridge. The fixed peer also needs its own power supply. |
| 24 V passive PoE injector and Ethernet cables | At least 1 set | Connects power and Ethernet to the bridge. The laptop connects to the injector's LAN port. |

## Portable power and connections

The setup uses a portable power supply capable of providing 12 V and 24 V simultaneously. The 12 V output supplies the servo system. The 24 V output supplies the wireless bridge through a passive PoE injector, allowing the mobile unit to operate outdoors without mains power. Check the actual power supply outputs, connector polarity and servo supply connections against the equipment labels.

![Portable power supply with 12 V and 24 V connections](docs/images/power.jpg)

*The power supply is labelled 12V OUT and 24V IN/OUT. Verify the actual output before connecting it.*

![LiteBeam and DC-powered PoE injector](docs/images/poe.jpg)

*Connect power to DC, the bridge to PoE, and the laptop to LAN.*

```text
Fixed end                                          Mobile end
Power → LiteBeam Station  )) wireless link ((  LiteBeam AP ← two-axis gimbal
                                                    │ Ethernet
Portable power 24 V → injector DC                PoE port
                           injector LAN ← Ethernet → laptop
Portable power 12 V → servo power system → pan servo ID 1 / tilt servo ID 2
Laptop USB → Feetech debug board / serial interface → servo communication bus
```

In the tested configuration, the gimbal-mounted bridge is AP PtP and the fixed bridge is Station PtP. Configure matching wireless network credentials and distinct management IP addresses in advance. The AP selects the channel and the Station follows after association. Access to the mobile management page over Ethernet does not establish that the wireless link is associated.

The official LiteBeam 5AC Gen2 specification lists 24 V passive PoE, with pins 4 and 5 positive and pins 7 and 8 return. The pictured injector has the same markings. For other equipment, verify the bridge model, injector voltage, polarity and pinout before connection. [Ubiquiti specifications](https://techspecs.ui.com/uisp/wireless/litebeam-5ac?subcategory=all-wireless)

## Search process

1. The laptop reads the mobile bridge's airOS status over Ethernet and both servo positions over serial.
2. At the current tilt, it sweeps the horizontal range from one end to the other, recording bidirectional RSSI to compare promising regions.
3. It samples and fits a horizontal and vertical cross around a candidate, then checks signal levels on both sides and after returning to the candidate.
4. The gimbal holds the selected position and records position and signal data. If the first sweep has no valid bidirectional signal, it sweeps in reverse. If both fail, it reports the result and attempts to return to the starting position.

If neither horizontal sweep finds a signal, adjust the tilt or check the peer before retrying. Reflections and changing conditions can produce local peaks. Verify indoor results on the actual outdoor link. Outdoor links beyond 3 km have not yet been validated for this project.

## Installation and first-time setup

Install Python 3.10 or later and the USB serial driver on the Windows laptop. While online, install dependencies in the project directory. Prepare Python, drivers and dependencies before going offline.

```powershell
python -m pip install -r requirements.txt
```

The servo SDK is included in `vendor/`; its license is in `vendor/LICENSE.ftservo`. After mounting the equipment, check cable clearance and the complete travel range, confirm hardware limits, servo IDs and enable state, and close the FD utility before accessing its serial port. Follow the markings on the actual power board and servo equipment.

Configure the laptop's wired interface with an unused address in the same subnet as the mobile bridge. Replace the example addresses and port with the values used on site.

```powershell
# Read both axes without movement. The default port is COM4.
python .\bridge_alignment.py status

# Display the bridge certificate fingerprint and verify it through a trusted channel.
python .\bridge_alignment.py --ap 192.168.1.103 --source 192.168.1.66 fingerprint

# Replace the placeholder with the verified SHA-256 fingerprint.
python .\bridge_alignment.py --ap 192.168.1.103 --source 192.168.1.66 --fingerprint VERIFIED_SHA256 save-web-login

# Once associated, read both signal directions. Use the actual Station wireless MAC.
python .\bridge_alignment.py --ap 192.168.1.103 --source 192.168.1.66 --station-mac STATION_MAC --web sample
```

## Outdoor testing

Set up and power both ends. Connect the laptop to the mobile injector's LAN port and the servo debug board. Confirm the wireless pairing settings on both ends and wired management access to the mobile end.

```powershell
# Show the plan without moving the gimbal.
python .\bridge_coarse_cross.py --source 192.168.1.66 --station-mac STATION_MAC

# Run the horizontal sweep and two-axis refinement. This moves the gimbal.
python .\bridge_coarse_cross.py --source 192.168.1.66 --station-mac STATION_MAC --execute
```

If needed, add `--port COM5` or `--ap ACTUAL_IP`. Stay by the equipment during a search and confirm that the limits, mount and cables allow the full travel range. Logs are written under `logs/alignment/`. Search time varies with travel distance, servo feedback and wireless association.

## Authentication and credentials

On first setup, the program verifies the airOS login and stores the username, password and certificate fingerprint encrypted with the current Windows user's DPAPI under `%LOCALAPPDATA%/LiteBeamAlignment/`. Set this up again for a different Windows account or computer.

The program checks the certificate's SHA-256 fingerprint on each HTTPS connection and submits credentials to `/api/auth`. The returned cookie and `X-CSRF-ID` are held in process memory and sent when reading `/status.cgi`. Verify the initial fingerprint through a trusted channel.

## Tests and license

```powershell
python -m unittest test_bridge_pan_coarse test_gimbal_safety
```

This project uses the MIT License. Feetech SDK copyright and license are preserved in `vendor/LICENSE.ftservo`.
