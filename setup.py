from glob import glob

from pybind11.setup_helpers import Pybind11Extension
from setuptools import setup

setup(
    ext_modules=[
        Pybind11Extension(
            "motion_planning_lab.native",
            ["src/route.cpp"],
            include_dirs=["include"],
            depends=sorted(glob("include/motion_planning_lab/*.hpp")),
            cxx_std=20,
        )
    ]
)
