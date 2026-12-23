from setuptools import find_packages, setup

package_name = "cell_task"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Matias Lopez",
    maintainer_email="ml3280199@gmail.com",
    description="Task layer of the UR5e manipulation cell.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            # Added in milestone 4, once MoveIt is planning.
            # "pick_place = cell_task.node:main",
        ],
    },
)
