#!/bin/bash
# portcheck.sh PORT -> exit 0 если UDP-порт свободен (нет локального сокета), 1 если занят.
# Читает /proc/net/udp(6) напрямую (не зависит от ss/gawk). Работает и на хосте, и в контейнере (сеть общая).
H=$(printf '%04X' "$1")
cat /proc/net/udp /proc/net/udp6 2>/dev/null | awk -v h="$H" '
  $2 ~ /:/ { n = split($2, a, ":"); if (toupper(a[n]) == h) f = 1 }
  END { exit f ? 1 : 0 }'
