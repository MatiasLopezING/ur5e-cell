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
            "scene_builder = cell_task.scene_node:main",
            "home = cell_task.home_node:main",
            "approach = cell_task.approach_node:main",
            "descend = cell_task.descent_node:main",
            "pick_place = cell_task.task_node:main",
            "reset = cell_task.reset_node:main",
            "seating = cell_task.seating_node:main",
        ],
    },
)
