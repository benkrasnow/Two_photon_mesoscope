# Two-Photon Mesoscope

A home-built two-photon laser-scanning mesoscope for imaging whole small specimens in 3D: cleared and stained fish, frogs and mice, plants. A femtosecond 1064 nm laser is scanned by an XY2-100 galvo head, focused through a scan lens, and the fluorescence is collected by a PMT. A Teensy 3.2 drives the galvos, the Z stage and the laser blanking, and digitises the PMT. Everything is run from a browser page over Web Serial, and the 3D volumes can be explored in a standalone viewer page.

![Volume viewer showing a cleared fish skeleton](volume_viewer_screenshot.png)

## Quick start: explore the data

No installation and no microscope are needed. Everything runs locally in your browser.

1. **Download the viewer.** Save [`volume_viewer.html`](volume_viewer.html) to your computer: open it on GitHub and click the "Download raw file" button.
2. **Download one volume.** From the [raw data folder on Google Drive](https://drive.google.com/drive/folders/14NlZ5FJj7cfhIhAFXDKfdTyYifADeMJD?usp=sharing), download one matching pair of files:
   - `volume_<date>.json`, the scan metadata, and
   - `volume_<date>_ch0.u16`, the raw 16-bit voxel data.

   Both files must have the same name stem. The `.u16` files are large (often 100 MB or more).
3. **Open the viewer.** Double-click `volume_viewer.html`. It opens in your web browser; a recent Chrome or Edge is recommended.
4. **Load the volume.** Click **Open files…** and select *both* the `.json` and the `.u16` file together (Ctrl-click or Shift-click). You can also drag both files onto the page.
5. **Explore:**
   - **Move through the volume:** click or drag in any of the three orthogonal views to move the crosshair, and use the mouse wheel over a view to step through slices.
   - **Animate the depth:** press **Play** (or the space bar) to loop through the depth (Z) planes.
   - **Adjust brightness and contrast:** drag the black and white handles on the histogram, and use the gamma slider. Try the **verdigris** colour map.
   - **Clean up the image:** turn on **Denoise** and **Hot pixels** to suppress noise and bright speckles.
   - **Deconvolve:** **Axial deconvolution** sharpens the depth (Z) direction; the result appears as a new channel you can switch to.

## Sample images

![Cleared fish head, two-photon, imaged through the Nikon 50 mm lens](fish_50mm.png)

**Fish, through the 50 mm camera lens.** Two-photon image of the head of a cleared and stained fish, taken with the reversed Nikon 50 mm f/2 as the scan lens. The jaws and teeth, eye, gill arches, pectoral fin, vertebrae and individual scales are visible.

| | |
|---|---|
| ![Cleared mouse pup skeleton, two-photon](mouse_pinky.png) | ![Cleared frog skeleton, two-photon](frog.png) |
| **Mouse pup ("pinky").** Two-photon image of a cleared mouse pup skeleton stained with alizarin red, showing the skull, ribs, limbs and vertebrae. | **Frog.** Two-photon image of a cleared and stained frog skeleton, showing the skull, spine, pelvis and long bones of the legs. |
| ![Diaphonized mouse pup in a dish](diaphonized%20mouse%20pinky.jpg) | ![Cleared and stained fish in the sample cuvette](fish%20color%20image.jpg) |
| **The mouse specimen.** The cleared ("diaphonized") mouse pup under normal light, with the bones stained red. | **The fish specimen.** The cleared and double-stained fish (bone red, cartilage blue) in its sample cuvette. |
| ![Two-photon emission visible in a dark room](frog%20two%20photon%20emission%20in%20dark%20room.jpg) | ![Frog imaged through an IR-cut filter (left) and with an added 532 nm bandpass filter (right)](IR%20shortpass%20on%20left%20%20%20%20%20%20%20shortpass%20with%20532nm%20filter%20on%20right.jpg) |
| **Two-photon emission you can see.** The frog specimen photographed in a dark room during a scan. The fluorescence is excited only near the laser focus, so it appears as bright spots inside the cuvette. | **Fluorescence vs. second-harmonic generation.** The frog imaged with an IR-cut filter only (left) and with the IR-cut filter plus a 532 nm bandpass filter (right). The 532 nm bandpass passes only light at half the 1064 nm laser wavelength, so the right image shows second-harmonic generation (SHG). |

## The instrument

![System overview](system%20overview.jpg)

**System overview.** The optical table, with the femtosecond laser at lower left, the beam expander, the XY2-100 galvo scanner at lower right, the PMT detector housing in the centre, the specimen cuvette on the Z stage, and the Teensy and driver electronics.

Optical path: femtosecond laser (1064 nm) → electromechanical shutter → attenuator (a rotating polarizing beam splitter inside a beam dump) → beam expander (10 mm beam) → XY2-100 galvo scanner → scan lens → specimen. Fluorescence is collected by a PMT above the specimen.

- **Laser.** An [Oscillate Photonics Kyma](https://oscillatephotonics.com/kyma) femtosecond 1064 nm laser.
- **Detector.** A used (eBay) Hamamatsu R3896-05 photomultiplier tube ([datasheet](https://www.hamamatsu.com/content/dam/hamamatsu-photonics/sites/documents/99_SALES_LIBRARY/etd/R3896_R12896_TPMS1084E.pdf)). The PMT anode feeds a transimpedance amplifier with a gain of 1 kΩ (1 V per mA), whose output goes to the Teensy ADC input.

- **Scan lens.** The system started with a 63 mm f-theta laser-marking lens. A Nikon 50 mm f/2 camera lens works much better. Mount it with the camera-body (rear) end facing the specimen and the front element facing the galvos.
- **Z stage.** A stepper-driven stage moves the specimen through focus to build up a 3D stack.

> **Laser safety.** This instrument uses an invisible, high-peak-power infrared laser. Use appropriate laser safety eyewear, beam blocks and enclosures.

## Software

### Volume viewer: [`volume_viewer.html`](volume_viewer.html)

This is a standalone, single-file viewer for saved volumes. It needs no server and no installation.

- Large orthogonal views (axial XY, coronal XZ, sagittal YZ) with a linked crosshair, physical aspect ratio, flip X/Y and Z stretch.
- A histogram of the whole volume with draggable black and white levels, gamma, and colour maps: gray, verdigris, green, hot and inverted.
- Denoising: Gaussian smoothing of the displayed slices, scaled to the voxel spacing.
- Hot-pixel filtering: pixels above a fixed threshold, or much brighter than their neighbours, are replaced by the neighbour mean.
- Playback through the Z planes at an adjustable speed.
- Axial deconvolution, Richardson–Lucy along Z, with three PSF options:
  - a model PSF (Lorentzian or Gaussian);
  - a PSF measured from a scan of a thin fluorescent sheet;
  - a PSF loaded from file.

  It runs in parallel Web Workers, and the result can be saved as a new volume.

### Femtosecond pulse demo: [`femtosecond_pulses.html`](femtosecond_pulses.html)

An interactive, single-file demo that shows visually how femtosecond pulses work: why a short pulse in time needs a broad spectrum. Download it and open it in a browser.

### Acquisition app: [`mesoscope.html`](mesoscope.html)

This controls the instrument over Web Serial. It needs Chrome or Edge and a Teensy running the firmware.

| | |
|---|---|
| ![Acquisition app, top](mesoscope%20screenshot%201.png) | ![Acquisition app, scan setup](mesoscope%20screenshot%202.png) |
| **Live controls.** Live PMT/ADC readout with a scrolling trace, Z stage control, and galvo and beam controls for bring-up. | **Scan setup.** The 2D scan region is drawn on a map of the galvo field (drag to move or resize). The 3D scan section sets the Z range, plane count, settle times and estimated scan time. |

Volumes are saved as `volume_<timestamp>.json` plus `volume_<timestamp>_chN.u16`, one `.u16` file per PMT channel.

## Firmware and hardware

- **Firmware:** [`TwoPhotonFirmware/TwoPhotonFirmware.ino`](TwoPhotonFirmware/TwoPhotonFirmware.ino), for a Teensy 3.2. Build with the Arduino IDE and Teensyduino, with *Board: Teensy 3.2 / 3.1* and *USB Type: Serial*. It handles:
  - XY2-100 galvo output, as differential pairs from GPIO with 330 Ω series resistors;
  - DMA-timed raster scans with synchronous ADC sampling;
  - stepper control for the Z stage, with acceleration and soft limits;
  - laser blanking.
- **Serial protocol:** [`PROTOCOL.md`](PROTOCOL.md) describes the binary packet format between the browser app and the firmware.
- **Wiring:** [`wiring_diagram.svg`](wiring_diagram.svg) shows how to connect the Teensy 3.2 to the galvo controller's DB15 (XY2-100) connector, the Z stage driver, laser blanking and the PMT input.

![Teensy to galvo wiring diagram](wiring_diagram.png)

## Data format

Each volume is a pair of files:

- **`volume_<timestamp>.json`** holds the metadata:
  - the scan configuration: galvo corners `x0, y0, x1, y1` in galvo counts, pixel counts `nx, ny`, dwell time, settle times, pattern and channel mask;
  - the Z position of each plane in µm (`zUm`);
  - the calibration (`mmPerCount`, `originCounts`);
  - the ADC full-scale voltage.
- **`volume_<timestamp>_chN.u16`** holds the raw voxels as unsigned 16-bit little-endian integers, ordered `[z][y][x]` with X varying fastest: `planes × ny × nx` values.

## License

MIT; see [LICENSE](LICENSE).
