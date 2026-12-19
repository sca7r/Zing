# Zing

Two-wheeled balancing box-carrying robot. Parametric FreeCAD model → checks → MuJoCo sim.

```bash
# CAD (FreeCAD 1.x): rebuild model, run checks, export sim
cd zing && freecadcmd cad/run_zing.py        # or exec cad/run_zing.py from the FreeCAD GUI console

# Sim
pip install mujoco scipy
python sim/test_zing.py                      # load, balance-with-push, grip + full swing
python -m mujoco.viewer --mjcf=sim/zing.xml  # look at it

# Lightweighting
python beso/run_plate.py                     # BESO of the yoke plate → beso/zing_beso.json
```

Brief: `docs/spec.md`. Status, open issues and next steps: `CLAUDE.md`.
