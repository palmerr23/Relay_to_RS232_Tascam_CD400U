# TASCAM CD400U Control - Relay closure to RS232 Serial

Hardware and software converting relay closure automation on a sound console to RS232 commands for Tascam professional CD players. While the software was written for a CD400U, it should work for any Tascam Pro CD/media player with RS232 control.


# Hardware

A PCB board design using a Raspberry Pi Pico or Pico 2 and MAX3232 serial to RS232 converters.

Tascam connection is via a DE-9 connector.

switch closure inputs for start and stop are provided.

A single 5V supply is required ay < 100mA.

The prototype used a spare USB port on a nearby computer.

# Software

Arduino based.

USB serial command line test options are available as well as switch closures.

# Case
The choice of case is left up to the constructor.

Panel cutouts for DB-9, 15 and 25 pin sockets are provided. 

The DE-9 connectors on the PCB are spaced at 35mm.

Overall panel designs are not provided as the prototype was built into a Tandy case that is no longer available.





