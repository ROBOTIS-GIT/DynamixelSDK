################################################################################
# Copyright 2018 ROBOTIS CO., LTD.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
################################################################################


from setuptools import setup, find_packages
import platform


authors_info = [
    ('Leon Jung', 'rwjung@robotis.com'),
    ('Wonho Yun', 'ywh@robotis.com'),
    ('Hyungyu Kim', 'kimhg@robotis.com'),
]

authors = ', '.join(author for author, _ in authors_info)
author_emails = ', '.join(email for _, email in authors_info)

setup(
    name='dynamixel_sdk',
    version='5.0.0',
    packages=['dynamixel_sdk'],
    package_dir={'': 'src'},
    license='Apache 2.0',
    description='Python bindings for the DYNAMIXEL SDK',
    long_description=open('README.txt').read(),
    url='https://github.com/ROBOTIS-GIT/DynamixelSDK',
    author=authors,
    author_email=author_emails,
    install_requires=['pyserial']
)
