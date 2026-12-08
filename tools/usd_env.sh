#!/usr/bin/env bash
# Source this to get a standalone Python with pxr + numpy/scipy/PIL/trimesh from the Isaac Sim 6.2 install,
# without launching Kit.   Usage:  source tools/usd_env.sh ; kpy script.py
ISAAC_SIM_PATH=${ISAAC_SIM_PATH:-${ISAAC_SIM_DIR:-$HOME/isaacsim}}; ISAAC_SIM_DIR=$ISAAC_SIM_PATH; export ISAAC_SIM_PATH
_E=$ISAAC_SIM_DIR/extscache
_L=$(ls -d $_E/omni.usd.libs-* | head -1)
_P=$(ls -d $_E/omni.usd.schema.physx-* | head -1)
_K=$(ls -d $_E/omni.kit.pip_archive-*/pip_prebundle | head -1)
_C=$ISAAC_SIM_DIR/exts/omni.pip.compute/pip_prebundle
export PYTHONPATH=$_L:$_P:$_K:$_C${PYTHONPATH:+:$PYTHONPATH}
export LD_LIBRARY_PATH=$_L/bin:$_P/bin${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
export PXR_PLUGINPATH_NAME=$_L/bin/usd:$_P/plugins/PhysxSchema/resources:$_P/plugins/PhysxSchemaAddition/resources${PXR_PLUGINPATH_NAME:+:$PXR_PLUGINPATH_NAME}
export OFFROAD_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")/.." && pwd)
kpy() { "$ISAAC_SIM_DIR/kit/python/bin/python3" "$@"; }
