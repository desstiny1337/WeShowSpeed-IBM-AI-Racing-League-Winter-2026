#!/bin/bash
echo "node cores:"; sinfo -h -p cpu_short -o "%n %c %m" | head -3
echo "host python3:"; python3 --version; python3 -c "import numpy;print('numpy',numpy.__version__)" 2>&1 | tail -1
