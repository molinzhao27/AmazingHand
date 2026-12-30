# One continuous pull through the real hand

This removable riser uses **two future shelf holes in the board**. Move the same empty housing between two positions 28 mm apart to test index and middle in turn. The height, tube ends, combs, wrist and palm match the ten-line routing. The only new part is the riser. The board, hand parts and housing can go back into the main build.

![Riser in the middle position. The orange line enters the empty housing, and the green tube leaves for the wrist.](preview.png)

**Hand pulls only.** This housing has no breakaway action. The lid carries its normal lettering but has no push tab. Fit no magnet, bolt armature, shuttles, motor, drum or spring module. Until tested there is no verified load rating. Keep eyes and hands out of the line of pull and clear of joints. Guard the line, clamp the board down, and let tension off slowly. Stop at the first sign of damage, binding, a shifting clamp, a pin backing out, **8 N on the line** or **5 N at a fingertip**, whichever comes first. Use a lower limit if required by the parts.

## Build in stages

1. Finish the [bare index trial](../START.md) first. Use a proven elastic return and leave the spread line slack with the finger against its inward stop. Use the [actual palm](../printing/plates/palm_10.3mf) for this test. Transfer the finger and moving base, leaving the test foot behind. Recheck pin retention. Follow the [assembly drawings](../build_guide/hand_assembly.pdf). If adding the [middle finger separately](plates/middle_only.3mf), its root pin is Ø2 × 14 mm, its next two and the spread pivot are Ø2 × 12 mm. Use four M2 × 4 and one M2 × 5 set screws. Omit these parts later on the main plates.
2. Use the [board drawing](../layout/board.dxf) or [hole list](../layout/holes.csv) for the 400 × 820 × 12 mm board. Fit the [stand](../printing/plates/stand.3mf), [wrist](../printing/plates/wrist_fit.3mf), and [rear](../layout/plates/rear_comb.3mf) and [front](../layout/plates/front_comb.3mf) guides in their final positions. Use eight M4 × 25 screws with washers and nuts underneath. Leave clearance below the board. See [stand fasteners](../bench/README.md#hardware).
3. Print [line_test.3mf](plates/line_test.3mf) once in PETG. Allow 101.1 g and about 4 h 39 min on the Kobra X. The top of the riser is printed on the bed. Check flatness, then deburr every lip and check both line slots. The other pieces are the standard base, lid, and two little round nut seats. Keep both seats. The [middle-only print](plates/middle_only.3mf) adds 15.5 g and about 62 min if needed.
4. Preload the two M3 lid nuts and printed seats in the base. On the **loose** riser put the housing over the hole pair nearest the M4 posts for [index](index_flex.step), one pair farther in for [middle](middle_flex.step). Place the arrow toward the hand. Fit two M3 × 20 button screws from above and two M3 nuts under the 4 mm deck. Hold the lower nuts with a socket no wider than 10 mm. Fit the lid last with two more M3 × 20 buttons. Total for one housing is four screws and four nuts.
5. Use two M4 × 65 with washers and nuts below the board to secure the riser. The holes are **23 mm from the left edge and 245 and 378 mm from the motor end**. The upper deck is 46.3 mm high, the cable runs 57 mm above the board. No shelf or spacers during this test. Confirm the board is level and the riser does not rock.
6. Use the matching guide holes. The [drawing](../layout/layout.json) gives each centre in rack coordinates. Fit 2 × 1 mm PTFE square to both stops. Start long and trim in place. Index needs about 398.6 mm to the thumb-side wrist port at (−24, 0) mm. Middle needs about 409.6 mm to the other column at (+24, +7.2) mm. Each cut includes 8 mm inside the housing and 17.5 mm in the fitting. Keep one continuous length of 0.5 mm braid, about 1.2 m before trimming, through the finger, wrist, sheath and both end slots of the empty housing. Check that tightening the lid leaves it sliding freely. Do not use the separate shuttle cuts yet.

## Measure at the drive end

Draw a fine ink mark on the braid around the future drum axis (board Y = 0, 55 mm from the short edge). Align a ruler there, parallel to the line. Read square on. Ignore the lid graduations during this test. Use a 0–10 N spring scale and pull along the axis, 57 mm above the board.

- Set zero straight with slack taken out. On the first slow pull note the observed rest posture and mark its position on the ruler. Record the force there on pull and on easing. The **finger alone** takes up 4.95 mm for index rest and 6.20 mm for middle rest. The complete route adds compliance. Check actual finger shape, not just distance.
- Record the maximum observed force, the travel required to reach the intended curl and the signed offset on release. If the curl is unreachable within the limits, **stop** and note why. Never make up an endpoint. Pulling the finger alone takes 24.13 mm for index and 26.62 mm for middle from straight. The budget uses 26.63 mm to include the spread endpoint.
- Run five slow cycles with each bare digit. Repeat after covering it with the intended glove. Release all tension before removing or moving the housing. Keep the same measurement point and viewing angle. The short length outside the scale, an empty housing and the missing coupler make this an approximation of the assembled route.
- Copy [blank.csv](blank.csv). Rename the copy and fill complete rows only. Leave unused rows entirely blank after the cycle number. From `cad/personal` run `python -m hardware.lane.readings my_test.csv`. Run without a filename for design calculations only. A partial or stopped trial cannot clear the design for power.

## Why this test matters

After the drum tolerances, the model leaves about 32.47 mm for the complete stroke including slack and play. The checker subtracts 1.3 mm for slack and play from that allowance and flags less than 1 mm left after the longest observed stroke. Actual release and drum seating still need separate checks.

With the same friction assumption on every guide, the concentrated full-wrap calculation needs 10.28 N for middle flexion. At the assumed 5.095 N hand load, the effective friction coefficient would have to fall from 0.12 to about **0.108** or lower to stay under 9.6 N. At unchanged friction, the equivalent hand load would need to be under about **4.76 N**. These are model sensitivities, not instructions to increase the pull. Use the [separate tube test](../sheaths/README.md), inspect the lips and compare elastic preload while checking return to zero. A stiffer sheath can recover stroke without necessarily reducing force. Never raise the breakaway setting to compensate.

## Check and remove

[Fixture report](fixture.json) · [Slicer report](printing.json) · [Index STEP](index_flex.step) · [Middle STEP](middle_flex.step)

Each STEP contains a board cutaway and the unpowered housing. The CAD checks both mounting positions, fasteners, nut support, socket clearance and a 0.5 mm straight line through the housing. It omits lid text and the deliberate compression of PTFE under the lid. These checks do not establish strength or pull force. For a later bench build, remove the entire riser before installing the aluminium shelf. Two M4 screws return to the shelf. Count the housing once. Test the [actual release](../release/README.md) separately.
