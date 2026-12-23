# Quality-of-life improvements

This page documents conveniences added in the current refactor branch that are easy to miss.

## Adjust dynamic range of muscle image during live preview

In the `run-spotlight` GUI, two histograms are now displayed under the muscle live preview widget when muscle imaging is enabled, one for the calcium camera (green channel) and one for the fiducial camera (red channel). The user can move the two sliders on each histogram to adjust the minimum and maximum pixel values that map to zero and full intensity in that channel of the live preview. Each camera's histogram range and initial display range are set in the recorder config (`muscle_camera/histogram_display_{min,max}_<camera>` and `muscle_camera/default_display_{vmin,vmax}_<camera>`).


## Status display on the trigger controller

On the physical trigger control box, a display now shows the program status, behavior camera frame rate, behavior-muscle synchronization ratio, behavior camera exposure time, and muscle camera effective exposure (light-on) time.


## Functional on/off switch

The on/off switch on the trigger control box now logically disables triggering and physically cuts the board's 5V rail, which powers the CCS light controller triggers, the isolated camera/LED trigger outputs, and the global illumination. Consequently, at the end of an experiment, the user only needs to flip this switch. The USB-C cable and main power supply for the light controller can remain plugged in.


## Save-directory path increment in the GUI

The **Increment** button in the `run-spotlight` increments the numbers at the end of the save directory until such path is free. If the path does not end with a number ,a number is appended to the path.

When the user clicks **Record**, if the save directory exists or is non-empty, a pop-up window appears, giving the user the options of aborting, auto-incrementing the save path, or overwriting existing data.


## Consolidated behavior camera configuration

Previously certain parameters of the behavior camera and frame grabber were configured separately in the EGrabber Studio GUI, specifically by running a `config.js` script. This is no longer necessary, as the host-side C++ programs do this through the EGrabber C++ SDK.


## `reset-camera` — OS-level camera recovery

In case something goes wrong and the cameras get stuck after an unclean exit, a new `reset-camera` tool can reset the cameras at the OS level. In most cases, the user no longer needs to physically unplug/replug the cameras or restart the computer.

```bash
reset-camera behavior   # PCI reset of the Euresys frame grabber
reset-camera muscle     # disable + re-enable both PCO cameras' USB links
```

`reset-camera muscle` also prints each muscle camera's serial number and USB link speed, and warns if a camera fell back to USB 2.0 (see [Troubleshooting](troubleshooting.md#muscle-frames-arrive-at-about-19-hz--usb-20-link)).

Note, however, that **this does not replace hardware power cycling**.


## `reset-stages` — home and center the motion stages

`reset-stages` homes both motion stages, waits for homing to finish, then moves them to the middle of their range at 30 mm/s.

```bash
reset-stages   # alias set up by init-spotlight.sh; otherwise: reset-stages -p PROFILE_DIR
```

## Total behavior frames no longer needs to be a multiple of 3

The total number of behavior frames in the recording no longer needs to be a multiple of 3. In case where the remainder is 1 or 2, the the last two or one channel of the pseudo-RGB behavior image is black, and the associated metadata CSV file contains only information for the frames that exist. Note that the more reliable way to detect whether the last pseudo-RGB image contains empty channels is to check the number of lines in the metadata file, as the empty channels will not be completely dark due to JPEG compression.

Accordingly, the frame index in the experiment protocol string no longer needs to be a multiple of 3.


> [!NOTE]
> 
> The following improvements are not exposed to the user.
>
> ## Trigger controller auto-reset at startup
> 
> Every host-side program that talks to the trigger controller (`run-spotlight`, `align-cameras`, `run-arena-registration-scan`) now reboots the controller into a clean, known state the moment it opens the serial port (equivalent to physically pressing the reset button on the trigger controller). This makes recovery from bad states (e.g., when host-side programs crash) more robust.
> 
> 
> ## Trigger firmware now built with PlatformIO, not the Arduino IDE
> 
> The trigger firmware (`trigger_firmware/`) is built and flashed with **PlatformIO** instead of the Arduino IDE.  PlatformIO resolves the board, toolchain, and library dependencies automatically from `trigger_firmware/platformio.ini`, which simplifies library installation. See [Installation & compilation](../developers_manual/installation_compilation.md#step-3-build-and-upload-trigger-firmware) for how to compile and upload .
> 
> 
> ## More robust state control for the muscle camera
> 
> The muscle camera server now calls `PCO_InitializeLib()` and `PCO_CleanupLib()` to ensure proper global state of the PCO camera. This reduces the frequency of having to power cycle the camera.
> 
> 
> ## Integrated motion stage configuration
> 
> Previously, certain parameters of the Zaber motion stages (e.g., speed limit, acceleration, ramp time) were configured separately in the Zaber Launch GUI. These are now set inf `recorder_config.yaml` and applied to the stages upon launch of host-side Spotlight programs, thereby improving the reproducibility of experiments.