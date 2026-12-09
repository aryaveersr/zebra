from glob import glob
from os import path

from setuptools import setup

package_name = "zebra_description"
dir = path.join("share", package_name)


setup(
    name=package_name,
    version="0.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        (dir, ["package.xml"]),
        (path.join(dir, "rviz"), glob("rviz/*.rviz")),
        (path.join(dir, "urdf"), [f for f in glob("urdf/*") if path.isfile(f)]),
        (path.join(dir, "urdf/meshes"), glob("urdf/meshes/*")),
        (path.join(dir, "launch"), glob("launch/*.launch.py")),
        (path.join(dir, "config"), glob("config/*")),
        (path.join(dir, "worlds"), glob("worlds/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="author",
    maintainer_email="todo@todo.com",
    description="The " + package_name + " package",
    license="TODO: License declaration",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [],
    },
)
