# Third-party material

**Nothing from the list below is included in this repository.** The tools read copies you download yourself, under their owners' terms.

| What | Used for | Licence |
|---|---|---|
| ContactNets cube tosses, DAIR Lab (github.com/DAIRLab/contact-nets) | Cube-toss comparison | BSD-3-Clause |
| cassie_impact_dataset, DAIR Lab (github.com/DAIRLab/cassie_impact_dataset) | Cassie comparison | BSD-3-Clause |
| Double-pendulum recordings, Myers et al. (2020) | Double-pendulum comparison | Stated two ways: GPL v3 in the paper, CC BY 4.0 on Mendeley Data |
| OpenArm V1 model files, Enactic | Robot-arm comparison with MuJoCo | Apache-2.0 |
| Blackbird flight dataset, MIT (github.com/mit-aera/Blackbird-Dataset) | `tools/blackbird_to_reality.py` can convert it | See the dataset |

A few measured values are quoted as facts with their source: for example the Crazyflie's mass and inertia in
`crates/riftphys-reality/scenes/crazyflie_bl.json`, and the published Drake, Bullet and MuJoCo scores in `docs/`.

**Rust dependencies** are fetched by Cargo under their own licences, all permissive. If you distribute a built copy of the visualizer, note that
it contains fonts from `epaint_default_fonts`, under the SIL Open Font License and the Ubuntu Font Licence. Include those licence texts with it.
