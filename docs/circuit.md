# Circuit

The electrical design is a Cirkit Designer project, shared by the team:

<https://app.cirkitdesigner.com/project/d6d1b86e-73e9-47e0-a886-7f1025454ae2>

It replaces the Proteus file used earlier in the project.

The wiring in the finished robot follows the same scheme: battery and fuse to the main switch, battery straight to the MDD10A, XL4015 buck for the 5 V rail, ESP32-S3 on that rail, sensors on the I2C bus behind the TCA9548A, and one shared ground through the WAGO connectors.
