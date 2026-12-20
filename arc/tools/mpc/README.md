# UAM MPC code generation

The C++ wrappers `arc/include/manipulation/mpc/fullyact.h` and `underact.h` use
the acados solvers generated into:

- `arc/third_party/acados_generated/uam_mpc/`
- `arc/third_party/acados_generated/uam_mpc_underactuated/`

Regenerate after changing the model, URDF, weights or parameters:

```bash
export ACADOS_SOURCE_DIR=/path/to/acados
export PYTHONPATH=$ACADOS_SOURCE_DIR/interfaces/acados_template:$PWD/arc/tools/mpc
export LD_LIBRARY_PATH=$ACADOS_SOURCE_DIR/lib:$LD_LIBRARY_PATH

/usr/bin/python3 arc/tools/mpc/generate_uam_mpc.py
/usr/bin/python3 arc/tools/mpc/generate_uam_mpc_underactuated.py
/usr/bin/python3 arc/tools/mpc/generate_wrench_mhe.py
```

Both MPC generators build the default `none` arm model: geometric/kinematic
terms and rotor allocation are read from `bringup/urdf/ua_quad.urdf`, while the
arm reaction torque is computed outside the OCP by `ArmDynamics` and passed in
as `armTorqueExt`. The MPC state is expressed at the whole-body CoM, with
runtime mass/CoM/inertia and gravity passed as acados parameters. The runtime
whole-body CoM Jacobian is passed as the 12-value `comJacobian` parameter
(immediately after `actuatorTimeConstant`, before `uPrev`); the EE velocity
cost uses `(eeJacobian - comJacobian) * jointVelocity`. Physical state/control
bounds and the UnderAct rotor-torque constraint are runtime configuration
(`mpc.constraints.*` / `ArmConfig` / URDF) written by the C++ wrappers when the
solver is initialized; the generated solver only reserves the constraint layout
and internal numerical bounds. Runtime C++ uses the same URDF through KDL in
`arc/include/manipulation/core/robotmodel.h`, and the payload (`tool_link` point
mass) updates the whole-body model and Com/Jacobian.

Use `--output-dir` to generate into a scratch directory without updating the
C++ wrapper hash. The wrapper also stores the FNV-1a fingerprint of the URDF
used for generation; `MpcBackendBase` rejects a runtime `description_file`
whose contents do not match it, so changing the URDF requires regenerating the
MPC models.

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
