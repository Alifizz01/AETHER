# Archive

The Python implementation of AETHER and its browser studio, as they were before the C++ rewrite
in December 2026. It stays here as the reference: the numbers the C++ tests compare against
(`tests/golden/*.json`) are generated from this code.

| Folder | Content |
|---|---|
| `python/aether` | the package: model, sim, hardware, analysis and the browser studio |
| `python/tests` | its pytest suite (121 tests) |
| `python/data` | the data files the package reads |

The earlier logo, README figures and studio screenshots were removed from the repository. They
remain in the git history before the C++ rewrite.

Run the reference tests (needs Python 3.10 or newer with numpy, matplotlib and pytest):

    cd archive/python
    python -m pytest -q

Regenerate the golden numbers, from the repository root:

    python tests/golden/dump_model.py
    python tests/golden/dump_sim.py
    python tests/golden/dump_hardware.py
    python tests/golden/dump_analysis.py

`analysis.json` holds a `frozen_at` time stamp, so that file differs in five fields from run to
run. Everything else is reproduced byte for byte.
