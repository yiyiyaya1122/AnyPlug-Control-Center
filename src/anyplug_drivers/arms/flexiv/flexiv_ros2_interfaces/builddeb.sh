#!/bin/bash

rosdep install -r -y --from-paths . --rosdistro humble --ignore-src
bloom-generate rosdebian
fakeroot debian/rules binary