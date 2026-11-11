from setuptools import setup

setup(
    name="delta_sim",
    version="1.0.0",
    packages=["delta_sim"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/delta_sim"]),
                ("share/delta_sim", ["package.xml"])],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": ["sim = delta_sim.sim_node:main",
                                      "camera_window = delta_sim.camera_window:main"]},
)
