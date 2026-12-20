db9_gpio_rpi
==============
db9_gpio_rpi is a driver (Linux kernel module) for DB9 joysticks and gamepads connected to Raspberry Pi's GPIO. See [wikipage](https://github.com/RetroPie/RetroPie-Setup/wiki/GPIO-Modules#db9_gpio_rpi) for further details.

GPIO pin layouts
---------------------------------------------------
The module supports two wiring layouts, selected at load time with the
`gpio_layout` parameter:

- `gpio_layout=0`: original RetroPie wiring (default).
- `gpio_layout=1`: BMC64-compatible wiring.

For example, to use two single-button joysticks with the BMC64 pin layout:

```sh
sudo modprobe db9_gpio_rpi map=1,1 gpio_layout=1
```

The `map` parameter still selects the controller type for each port.
Existing configurations without `gpio_layout` continue to use RetroPie wiring.
Unload the module before changing the layout (and power off the Pi before
rewiring). To make the setting persistent, add `gpio_layout=1` to the existing
module options in `/etc/modprobe.d/`, for example:

```conf
options db9_gpio_rpi map=1,1 gpio_layout=1
```

See [the driver README](db9_gpio_rpi/README) for the BCM GPIO pin assignments.
Select the layout and controller type that match your adapter's wiring.

Building dkms package on RPi
---------------------------------------------------
1. cd db9_gpio_rpi
2. ./build_dpkg-deb.sh
