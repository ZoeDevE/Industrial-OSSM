# Industrial OSSM

The Industrial OSSM is designed to be as powerfull as possible machine using CNC and lasercut components to provide rigid machine capable of around 50KG pushing force.

The goals for this machine are:

* Able to push with \~50KG force
* Handle large toys using exchangeable front plates
* Limit on the number of part suppliers
* Large stroke length
* Only CNC where neccessary, plate preferred for the reduced costs

To reach the force goal the 60AIM40 is chosen it provides 3Nm torque. This is further increased with a 3:1 reducer. Which is used to drive mod 1 rack and pinion drive with a 32 teeth pinion gear.

![machine](Images/machine.png)

**This project is a work in progress, the parts list is not complete and will most likely change**

## Electronics

For this machine I have designed I custom 36V capable PCB that is able the handle the large current of the motor. It is based on the original OSSM PCB. But the ESP32 has been swapped for an ESP32-S3 and the analog circuitry has been removed. The connection to the motor is made over RS485. There are optional headers for end stops and dir/step signals. But these are not used at the moment.

All power connections are done with screw terminals. The RS485 connection to motor reuses the cable that is supplied with the motor.

## Firmware

The hardware currently runs a customised version of the Rust firmware. [See my forks industrial branch](https://github.com/ZoeDevE/ossm/tree/industrial).

## Parts list

|Part name|Quantity|Link|
|-|-|-|
|60AIM40|1|https://www.alibaba.com/product-detail/CANBus-Integrated-60-BLDC-Servo-Motor\_1600170708404.html|
|E-BHH25H-1-L700-ZA-C-E20|1|https://jlcmc.com/product/s/B03/E-BHH/Economical-Linear-Guide-High-Assembly-Square-Type-15202530-Heavy-Duty-Type#selection-tab|
|CALC-C2-J-1.0-ZB-L550-K5-B120|1|https://jlcmc.com/product/s/C06/CALC/Straight-rack-Number-of-holes-specified-type?k=CALC-C2-J-1.0-ZB-L550-K5-B120\&productModelNumber=CALC-C2-J-1.0-ZB-L%5B500\~1000%2F1%5D-K%5B2\~6%2F1%5D-B%5B50\~500%2F1%5D\&productCode=CALC-C2-J|
|CCLD-C2E1-EJ-1.0-32-B10-B-P14|1|https://jlcmc.com/product/s/C06/CCLD/Standard-Spur-Gear-Pressure-Angle-20-Module-1|
|Side plate|2|https://jlccnc.com/sheet-metal-quote|
|Plate small|1|https://jlccnc.com/sheet-metal-quote|
|Plate large|Optional|https://jlccnc.com/sheet-metal-quote|
|Affector mount|1|https://jlccnc.com/cnc-machining-quote|
|Carriage plate|1|https://jlccnc.com/cnc-machining-quote|
|3:1 60mm reducer|1|https://www.omc-stepperonline.com/tg-series-60mm-3-1-planetary-gearbox-backlash-10arc-min-for-servo-motors-tg60-g3|
|100cm 4545|2|https://www.aluxprofile.com/aluminium-slot-profile-4545/a4191|
|35cm 4545|2|https://www.aluxprofile.com/aluminium-slot-profile-4545/a4191|
|M8 clamp handle|2|https://www.aluxprofile.com/clamp-lever-m8x20/a3889|
|M6 clamp handle|2|https://www.aluxprofile.com/clamp-lever-m6x55/a3750|
|Cover 4545|4|https://www.aluxprofile.com/cover-cap-4545/a4195|
|Cover profile 4545|1M|https://www.aluxprofile.com/cover-profile-non-skid-45-profiles/a4243|
|Corner|4|https://www.aluxprofile.com/corner-bracket-4590/a4182?filter=98\&m=4294|
|36V 12.5A PSU|1|https://www.digikey.com/en/products/detail/mornsun-america-llc/LM450-20B36/21264342|
|Vac-u-lock adapter|1|https://eu.f-machine.com/index.php/vac-u-lock-barb-detail|
|M8 to M6 20x20mm thread adapter|1|https://www.amazon.nl/dp/B0DS518CPN?ref_=ppx_hzod_title_dt_b_fed_asin_title_0_2&th=1|

## 3D printer parts

|Part name|Quantity|
|-|-|
|End stop|2|
|Hinge plate|2|
|Rack spacer|5|
|Motor adapter flange|1|
|PCBBase|1|
|CoverPCB|1|
|MotorPCBMount|2|

## Tools / necessary supplies

* Lithium grease
* Grease gun
* Zip ties
* Thread locker
* [Remote](https://github.com/ortlof/OSSM-M5-Remote) / [Firmware](https://github.com/lowbaud/OSSM-M5-Remote-Redux)

## Open issues

1. Micro adjustments of the motor at stand still causing noise
2. Complete parts list
3. Cleanup electronic BOM
4. Homing routine sometimes does not finish
5. Bottom hinge plates are 3d printed

## AI usage
Large portions of the mechanical design and modeling has been done with claude. With the help of this the design can be shared with other people.
