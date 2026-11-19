# spectra-flight

PX4 flight log analysis: an engine that turns a ULog into findings with evidence, and a
Qt 6 app that shows them on [Spectra](https://github.com/danlil240/Spectra) plots.

Status: early development. Design: [docs/design/design.md](docs/design/design.md),
physics model: [docs/design/physics-model.md](docs/design/physics-model.md).

## Development setup

```
python -m venv .venv
.venv/Scripts/python -m pip install -e ".[app,dev]"     # Linux: .venv/bin/python
.venv/Scripts/python -m pytest
```

The app needs Spectra's Python package and embed library. Until a wheel with the embed
library is published, point `SPECTRA_ROOT` at a Spectra source checkout that has been built
(default: `../Spectra`, library at `<root>/build-win/spectra_embed.dll` or
`<root>/build/libspectra_embed.so`).

Tests marked `reallog` use public PX4 logs from Flight Review; put them in `spike/logs/` or
set `SPECTRA_FLIGHT_TEST_LOGS`. They are skipped when the logs are absent.
