#!/bin/env bash 

set -xe 

source venv/bin/activate 

echo "Please start 214 on selector 1"

python explorer-fripuck.py
python explorer-legacy.py