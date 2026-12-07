import os
from glob import glob

from setuptools import find_packages, setup

package_name = "offroad_sim_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*")),
        # spawn_sim.py is a symlink to <repo>/tools/spawn_sim.py; the installed copy is the resolved file
        (os.path.join("share", package_name, "scripts"), ["scripts/spawn_sim.py", "scripts/run_isaac.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="Spawn an off-road Isaac Sim world and a robot USD from ROS 2.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "smoke_test = offroad_sim_bringup.smoke_test:main",
        ],
    },
)
