from setuptools import find_packages
from setuptools import setup

setup(
    name='quang_pkg',
    version='0.0.0',
    packages=find_packages(
        include=('quang_pkg', 'quang_pkg.*')),
)
