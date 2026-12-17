# FlightComputer26 firmware design

This Software Design Document describes the firmware at `c7473780c8c9`. Timing values come from the source and build defaults. They have not been measured on hardware.

[Read the PDF](../FlightComputer26-SDD.pdf) · [Download the Overleaf project](../FlightComputer26-SDD-Overleaf.zip)

Edit `sections/` for the write-up and `figures/` for TikZ diagrams. Update the firmware revision in `sections/guide.tex` and this file when refreshing the design. To use Overleaf, upload the ZIP as a new project and select XeLaTeX and `main.tex`.

## Rebuild both deliverables

From this directory with TeX Live and zip installed, run

```sh
latexmk -xelatex -interaction=nonstopmode -halt-on-error -outdir=build main.tex
cp build/main.pdf ../FlightComputer26-SDD.pdf
zip -FS ../FlightComputer26-SDD-Overleaf.zip main.tex metadata.tex layout.tex ubseds-brand.sty README.md assets/README.md assets/ubseds-logo.png sections/*.tex figures/*.tex
```

## Host checks

From the firmware repository root, run

```sh
cd tests
python3 -B -m unittest test_periodic_telemetry test_telemetry_rate test_sensor_dma_completion test_barometer_independent_acquisition test_sd_format_block
```

17 selected host checks passed. Recheck the configuration and timing on the target before treating these values as measured performance.
