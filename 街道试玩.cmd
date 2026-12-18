@echo off
cd /d "%~dp0"
"build\Release\delivery.exe" --scene delivery --playtest --seed 5 --set order.dist_min=50 --set order.dist_max=60 --set cars.enabled=0 --set swarm.enabled=0 %*
