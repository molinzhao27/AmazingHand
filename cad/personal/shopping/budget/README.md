# Ten independent motions for about $200

[Adjust the budget](index.html) · [Item prices and links](estimate.csv) · [Audit of the existing list](audit.csv) · [Travel and force by channel](motion.csv) · [First print](../../hardware/START.md)

**Price study only.** Keep the 199 mm open right hand, glove, relaxed pose, shortened ring finger and ten remote tendons. Replace the drive system on the desk. The aim is a slow, supervised, empty-hand demonstration. The current [STLs and wiring studies](../../hardware/README.md) still describe the unpowered reference design. The cheaper drums, mounts, releases, wiring and firmware have not been built or qualified.

## What I would buy first

1. **$29.75** buys the existing [pin kit](https://www.amazon.com/dp/B0G8ZHR9XQ), [M2 set screw assortment](https://www.amazon.com/dp/B073H68PJH), [braid](https://www.amazon.com/dp/B07TZRC3QY) and [shorter length of 1 mm elastic](https://www.michaels.com/product/1mm-stringing-elastic-cord-by-bead-landing-10442837). These are included in the totals. Start with the unpowered index trial. Confirm the elastic actually returns the finger after it has been stretched for a while.
2. Add a [white seamless nylon pair](https://www.antistat.com/product/esd-seamless-knit-gloves-nylon/) for **$3.68**. Use one finger of the spare glove for the fit check. With the [pose card](../../hardware/pose_gauge/pose_gauge.pdf), record travel, load and return with and without knit. The index trial stops at 8 N on the line or 5 N at the tip, sooner if anything binds.
3. If the pull test works, sample **one large and one small positional servo for $7.58** before ordering the other eight. Check the supplied arms, fasteners and loaded sweep. The longer middle finger and the short middle spread need their own trials. The 360° continuous-rotation versions cannot substitute here.

## Cash needed for a ten-motor prototype

Retail snapshots in USD, 29 December 2026 Pacific time. Both M2 assortments are included. Filament is excluded throughout the proposed budget. No charge for labor, the printer, computer or arm. These are parts prices before tax, freight, duties, failed prototypes and tools. [Waveshare](https://www.waveshare.com/help/shipping-terms.htm) can add international costs. Compare delivered totals before splitting orders.

| Item | Qty | Cost |
|---|---:|---:|
| Hand, wrist, all pins, M2 kits, braid, elastic and 5 m of tube | 1 set | $50.62 |
| White pair and 3 mm [EVA](https://www.hobbylobby.com/crafts-hobbies/basic-crafts/cosplay/white---cosplay-high-density-eva-foam---3mm/p/81004183) | 1 each | $10.17 |
| [MG996R](https://www.waveshare.com/product/robotics/motors-servos/servos/mg996r-servo.htm) for the four long finger bends | 4 × $4.99 | $19.96 |
| [MG90S](https://www.waveshare.com/mg90s-servo.htm) for four spreads, thumb bend and opposition | 6 × $2.59 | $15.54 |
| [ESP32-DevKitC-32E](https://www.mouser.com/en/ProductDetail/Espressif-Systems/ESP32-DevKitC-32E?qs=sGAEpiMZZMv0NwlthflBi3XYxq%3D%3D) with USB serial | 1 | $10.20 |
| [Tempest TEM-SBEC-06A](https://innov8tivedesigns.com/tempest-switching-bec-2-8s-6a.html) regulator, 5.5 V, 6 A total | 1 | $7.99 sale, normally $9.99 |
| DC jack, hold-to-run switch, seven fuse holders | 1 set | $27.97 |
| Fuses and split power harness | allowance | $13–26 |
| Printed desk mounts, guards, fastening hardware | allowance | $6–12 |
| Materials to try ten overload links and four compliant inserts | allowance | $8–20 |
| **Hand alone with a verified spare 12 V, 5 A brick** | | **$169.45–200.45** |
| [Dedicated GST60A12-P1J](https://www.digikey.com/en/products/detail/mean-well-usa-inc/GST60A12-P1J/7703712) for operation alongside the arm | 1 | +$19.40 |
| **Independent hand power** | | **$188.85–219.85** |

The dedicated version has $161.85 in priced parts plus $27–58 in estimates. The $200 target leaves $11.15 for tax, shipping and overruns at the low end. A [Pico H](https://www.digikey.com/en/products/detail/raspberry-pi/SC0917/16608257) driving the same ten signals saves $5.20. With a spare supply that gives **$164.25–195.25**. A $200 delivered, working hand is unproven.

**Assumed spares.** Check the [arm assortment](https://www.amazon.com/dp/B0DFWYJ9T1) for eight M3×10 buttons after reserving 18 for the arm. The expected 30 would leave four after both projects. Check head size, stand screw fit and nuts separately. Add $8.49 for [another M3 assortment](https://www.amazon.com/dp/B0GV4K44W2) if necessary. Keep the M2×16 screws and plain nuts for the thumb, separate from the arm's short M2 screws. Reuse suitable thread, adhesive, flat base offcut, clamps, USB data cable, IEC C13 cord and tools. The [full Amazon list](../README.md) prices the 0.9 mm key and 0–10 N scale at $15.58 together, all hand tool packs at $137.91. Borrow appropriate test instruments. A 10 N scale cannot verify a 12 N release.

## Which board makes sense?

| Option | Why choose it | Limitation |
|---|---|---|
| **Classic ESP32-DevKitC-32E** | One board, USB to the host, [16 hardware pulse channels](https://docs.espressif.com/projects/arduino-esp32/en/latest/libraries/ledc.html). Use ten. | Requires new firmware. No separate PWM expander is needed. The S3 has eight LEDC channels and C3 has six, so this plan specifically uses the original ESP32. |
| **Pico H** | $5, [16 PWM outputs](https://www.raspberrypi.com/documentation/pico-sdk/hardware.html) and USB. Cheapest wired pick. | Same need for a power harness and firmware. Adding a [$10.99 plug-in board](https://www.waveshare.com/product/pico-servo-driver.htm) duplicates the regulator. The [schematic](https://files.waveshare.com/upload/0/06/Pico_Servo_Driver_Sch.pdf) does not establish a continuous rating through the whole power path. |
| **Arm BusLinker V3** | Keep the [USB-to-serial interface](https://wiki.hiwonder.com/projects/BusLinker/en/latest/docs/1_BusLinker_V3.0_Servo_Debugging_Board_User_Manual.html) on the arm. Use one computer and two USB ports. | Its one-wire messages cannot drive ten ordinary PWM inputs. Even ten [$13.99 LX-824s](https://www.hiwonder.com/products/lx-824) plus just the covered hand reach $200.69. The LX-824's 6–8.4 V range does not overlap the arm's [HX-35H](https://www.hiwonder.com/products/hx-35h) and [HX-35HM](https://www.hiwonder.com/products/hx-35hm) ranges. Check protocol support independently. |
| **Ten smart micro servos** | [Waveshare SC09](https://www.waveshare.com/product/robotics/sc09-servo.htm) at $8.31 each in quantity plus a [$4.99 adapter](https://www.waveshare.com/product/modules/bus-servo-adapter-a.htm) brings back shaft feedback. [Feetech SCS0009](https://www.seeedstudio.com/Feetech-SCS0009-Servo-p-6535.html) is $90 for ten. | SC09 and adapter together cost $42.39 more than the ESP32 and mixed motors. Cable, power and torque validation still needed. Use the [SC-specific voltage guidance](https://www.waveshare.com/wiki/Bus_Servo_Adapter_%28A%29). Never send the arm voltage to these servos. |

The cheaper PWM servos still hold a commanded shaft angle internally. The computer loses position, temperature and load readback. A smart servo reports shaft position. Measuring finger angle or tendon force requires additional sensing. A paid-out or slipping line can hide a jam. Every digit still has separate bend and spread or opposition commands. The hinges within each digit continue to share one bend tendon. No assumption of ten simultaneous hard pulls, sustained grip, automatic opening on power loss or operation around people.

**My choice.** Use the original ESP32 if wireless diagnostics or other sensors matter. Stick with USB for commands during testing. Pick the Pico H to minimize spend. If shaft feedback is essential, test a single smart servo on the hardest pull before investing in a bus. Mixing servo families adds adapters, wiring and code. Replacing all ten with the $2.30 quantity-tier micros saves $12.50 but puts the middle curl at 63% of the advertised 4.8 V torque under the full-wrap case. The vendor gives no continuous rating.

## What replaces the electronics?

The working proposal is one USB controller for signals, a separate motor supply and a fused power harness. The controller costs $10.20. The regulator costs $7.99. The quoted jack, switch and fuse holders total $27.97. This prices the basic electrical hardware and wiring at **$59.16–72.16** with the spare brick, before motors. The detailed [line items](estimate.csv) separate advertised prices from allowances.

- Use the existing brick only for hand-only trials after confirming regulation, polarity, connector, voltage under load and current capacity. Disconnect it from the arm and bypass the BusLinker. **12 V goes only to the regulator input.** Both proposed motors specify 4.8–6 V. A nominal [5 V ±5% supply](https://www.meanwell.com/Upload/PDF/GST60A/GST60A-SPEC.PDF) can be at 4.75 V before any wire drop. This is why the estimate uses a single 5.5 V regulator.
- The [Tempest](https://innov8tivedesigns.com/tempest-switching-bec-2-8s-6a.html) is a candidate. At its published 6 A continuous limit, output power is 33 W. At an assumed 85% conversion efficiency that draws about 3.24 A at 12 V. Do not count burst ratings. Confirm the actual regulator, output lead and connectors can carry the measured load. A separate motor feed avoids routing current through USB, the microcontroller or a breadboard. Provide a common signal reference and check for backfeeding when either side is off. Verify 3.3 V input compatibility on both samples.
- One candidate [spring-return switch](https://www.westmarine.com/seafit-chrome-plated-toggle-switch---momentary-off-on-spst-22333124.html) removes motor input power when released. The provisional harness costs one input fuse, one branch per large motor and two groups of three small motors. [Choose protection](https://www.littelfuse.com/assetdocs/fuseology-selection-guide?assetguid=e0a12d55-c89a-4e06-94e0-9fe3281f889f) against the weakest lead, fault current, start pulses and time to disconnect. The example fuse link is for price only. Split groups further if necessary. A current-limited brick can retry before a fuse opens. A jam may never blow a fuse.
- Require a fresh deliberate enable after power loss, boot, watchdog reset or command timeout. Test power interruption with USB still live, including a held switch. The switch alone cannot prevent restart while held. Start with signals disabled, monitor the motor rail and check the actual startup behavior without horns. Add a hardware latch if the rig can restart unexpectedly. This is a supervised prototype without a safety-rated stop.
- The [servo current discussion from Pololu](https://www.pololu.com/blog/16/electrical-characteristics-of-servos-and-introduction-to-the-servo-control-interface) explains why free-running current is insufficient. Even [TowerPro's 1.4 A stall figure](https://towerpro.com.tw/product/mg996r/) for one MG996R variant would put four at 5.6 A, before the other six. The linked Waveshare lots have no verified stall curves. Bench-check starts, reversals, heating, voltage sag and braking spikes. Sequence moves and include ongoing hold current in the measurement. Stop if simultaneous demand or droop exceeds the measured limits.
- Mechanical overload protection, a way to unload all lines and guards are separate requirements. A gear train can stay loaded after cutoff. The project remains **unpowered** until the revised mechanics, isolation of faults, voltage and restart behavior pass review and guarded tests.

See [the cost audit and mechanical calculations](engineering.md) for the original $1,100 estimate, the larger drums and the limits of the cheaper design.
