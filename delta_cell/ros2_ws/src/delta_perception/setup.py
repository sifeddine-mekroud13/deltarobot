from setuptools import setup

setup(
    name="delta_perception",
    version="0.1.0",
    packages=["delta_perception"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/delta_perception"]),
                ("share/delta_perception", ["package.xml"])],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": ["perception = delta_perception.placeholder:main"]},
)
