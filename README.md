# Tűzkutató Mobilrobot Hőtérkép-építő Szimuláció (ROS 2 Jazzy)

ROS 2 alapú mobilrobot-szimuláció, amely egy 10x10 méteres, válaszfalakkal tagolt épület alaprajzán mozogva valós idejű hőtérképet épít és kritikus hőmérséklet (60 °C felett) esetén riasztást ad.

## Architektúra
* szimulacio_node: A robot kinematikája, fal-ütközésvédelem, 3D falak megjelenítése és valósághű (falak által árnyékolt, szenzorzajjal terhelt) hőmérséklet-szimuláció egy rejtett tűzfészekkel.
* hoterkep_epito_node: A mért hőmérsékleti adatokból valós idejű OccupancyGrid (/hoterkep) réteget épít az RViz2 számára.
* riaszto_node: Figyeli a /ho_szenzor értékét, és 60 °C felett piros vizuális riasztást jelenít meg.

## Indítás
1. Csomag fordítása:

    cd ~/ros2_ws
    colcon build --packages-select pon_gxh_tuzjelzo_kozpont
    source install/setup.bash

2. Teljes rendszer indítása (szimuláció + PS5 kontroller + RViz2):

    ros2 launch pon_gxh_tuzjelzo_kozpont hoterkep_launch.py

Billentyűzetes irányításhoz külön terminálban:

    ros2 run teleop_twist_keyboard teleop_twist_keyboard
* **AI-támogatás:** A fejlesztés, hibakeresés és dokumentáció összeállítása során AI-asszisztens (Google Gemini Neon modellje) támogatást vettem igénybe.
