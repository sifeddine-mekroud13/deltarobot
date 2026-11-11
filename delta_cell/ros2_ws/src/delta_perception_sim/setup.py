from setuptools import setup

setup(
    name="delta_perception_sim",
    version="1.0.0",
    packages=["delta_perception_sim"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/delta_perception_sim"]),
                ("share/delta_perception_sim", ["package.xml"])],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": ["perception_sim = delta_perception_sim.node:main"]},
)
