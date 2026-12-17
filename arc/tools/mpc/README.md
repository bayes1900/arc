# UAM MPC code generation

The C++ wrapper `arc/include/manipulation/mpc/fullyact.h` uses the acados solver generated into
`arc/third_party/acados_generated/uam_mpc/`.

Regenerate after changing the model or weights:

```bash
export ACADOS_SOURCE_DIR=/path/to/acados
export PYTHONPATH=$ACADOS_SOURCE_DIR/interfaces/acados_template
export LD_LIBRARY_PATH=$ACADOS_SOURCE_DIR/lib:$LD_LIBRARY_PATH

python3 arc/tools/mpc/generate_uam_mpc.py
```

The generator needs `casadi`, `numpy`, `scipy`, `jinja2`, and `acados_template`.
Generated `.o`, `.so`, `main_*.c`, and simulation-only files are ignored by
`arc/third_party/acados_generated/uam_mpc/.gitignore`; commit only the solver,
model, cost, and JSON files.

Build with the MPC wrapper enabled:

```bash
colcon build --packages-select arc \
  --cmake-args -DARC_BUILD_GRASP_MPC=ON \
  -DACADOS_SOURCE_DIR=$ACADOS_SOURCE_DIR
```
