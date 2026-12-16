from glob import glob
from setuptools import setup, find_packages

package_name = "peryton_nav"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="Peryton Technologies",
    maintainer_email="dev@peryton.in",
    description="GPS-denied navigation layer on top of PX4",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "vio_bridge = peryton_nav.vio_bridge:main",
            "origin_setter = peryton_nav.origin_setter:main",
            "health_monitor = peryton_nav.health_monitor:main",
            "safety_supervisor = peryton_nav.safety_supervisor:main",
            "fake_vio = peryton_nav.fake_vio:main",
            "fake_map = peryton_nav.fake_map:main",
            "navigator = peryton_nav.navigator:main",
            "gcs_bridge = peryton_nav.gcs_bridge:main",
            "map_manager = peryton_nav.map_manager:main",
        ],
    },
)
