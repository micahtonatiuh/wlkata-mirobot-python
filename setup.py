#!/usr/bin/env python3
"""Packaging metadata for the WLKATA Mirobot Python SDK."""

from pathlib import Path

import setuptools
from setuptools import find_packages

HERE = Path(__file__).parent
LONG_DESCRIPTION = (HERE / "README.md").read_text(encoding="utf-8")

setuptools.setup(
    name="wlkata-mirobot-python",
    version="0.2.0",
    description="WLKATA Mirobot Python SDK",
    author="Shunkai Xing",
    author_email="xingshunkai@qq.com",
    long_description=LONG_DESCRIPTION,
    # Up to 0.1.14 this read README.rst but declared it as markdown, so PyPI
    # rendered the description as raw text.
    long_description_content_type="text/markdown",
    url="https://github.com/mushroom-x/wlkata-mirobot-python",
    license="MIT",
    packages=find_packages(exclude=["script", "example", "doc", "tests"]),
    classifiers=[
        "Development Status :: 4 - Beta",
        "License :: OSI Approved :: MIT License",
        "Programming Language :: Python :: 3 :: Only",
        "Programming Language :: Python :: 3.9",
        "Programming Language :: Python :: 3.10",
        "Programming Language :: Python :: 3.11",
        "Programming Language :: Python :: 3.12",
        "Programming Language :: Python :: 3.13",
        "Programming Language :: Python :: 3.14",
        "Operating System :: OS Independent",
        "Operating System :: Microsoft :: Windows",
        "Operating System :: POSIX",
        "Operating System :: Unix",
        "Operating System :: MacOS",
        "Intended Audience :: Developers",
        "Intended Audience :: Education",
        "Intended Audience :: Manufacturing",
        "Intended Audience :: Science/Research",
        "Topic :: Education",
        "Topic :: Scientific/Engineering",
        "Topic :: Software Development :: Embedded Systems",
        "Topic :: System :: Hardware :: Hardware Drivers",
        "Topic :: Terminals :: Serial",
    ],
    python_requires=">=3.9",
    install_requires=["pyserial"],
    package_data={"wlkata_mirobot": ["resources/*"]},
    extras_require={"test": ["pytest"]},
)
