# Camera op een Raspberry Pi

De camera kan op een Raspberry Pi worden aangesloten, terwijl RViz op een andere computer (de development-computer) draait. Je start op beide computers **dezelfde launchfile**. Met het argument `mode` kies je welk deel er start.

| `mode` | Waar | Wat start er |
|---|---|---|
| `local` *(standaard)* | 1 computer | Alles: camera, URDF/TF, markers en RViz |
| `camera` | Raspberry Pi | Camera, URDF/TF, markers en beeldcompressie, geen RViz |
| `rviz` | Development-computer | Alleen RViz |

:::{note}
Werk je op 1 computer, dan verandert er niets. Laat `mode` weg en gebruik de launchfiles zoals in de andere hoofdstukken.
:::

## Snel starten

Op de Raspberry Pi (bijvoorbeeld via `ssh`):

```bash
ros2 launch my_depthai_python spatial_detector.launch.py mode:=camera
```

Op de development-computer:

```bash
ros2 launch my_depthai_python spatial_detector.launch.py mode:=rviz
```

De volgorde van starten maakt niet uit.

Dit werkt voor de volgende launchfiles:

| Package | Launchfile |
|---|---|
| `my_depthai_python` | `depthai_template.launch.py` |
| `my_depthai_python` | `spatial_detector.launch.py` |
| `my_depthai_object_tracking` | `kalman_tracking.launch.py` |
| `my_depthai_pose_estimation` | `hand_pose.launch.py` |
| `my_depthai_pose_estimation` | `human_pose.launch.py` |
| `my_depthai_pose_estimation` | `animal_pose.launch.py` |

Argumenten voor de camera, zoals `fps_limit`, `model_name` of `cam_pos_x`, geef je op de Raspberry Pi mee. Op de development-computer hebben ze geen effect.

## Installatie

Installeer op beide computers dezelfde versie van deze repository.

### Raspberry Pi

* Gebruik een 64-bit Ubuntu 24.04 met ROS2 Jazzy. Een versie zonder desktop is voldoende.
* Volg de [installatie](install.md), inclusief de udev rules en de DepthAI python dependency.
* RViz is op de Raspberry Pi niet nodig. Je kunt het overslaan bij het installeren van de dependencies:

```bash
cd ~/my_depthai_ws/
rosdep install --ignore-src --from-paths src -y --skip-keys rviz2
```

* Sluit de camera aan op een USB3-poort (blauw). Valt de camera weg, gebruik dan een USB-hub met eigen voeding of een Y-kabel.

### Development-computer

Volg de [installatie](install.md). De udev rules en de DepthAI python dependency zijn hier niet nodig als de camera alleen op de Raspberry Pi wordt gebruikt. De workspace moet wel gebouwd zijn, want RViz gebruikt de configuraties, berichten en het 3D-model van de camera uit deze workspace.

## Netwerk instellen

Beide computers moeten in hetzelfde netwerk zitten en dezelfde `ROS_DOMAIN_ID` gebruiken. Hier gebruiken we `0`, de standaardwaarde van ROS 2. Gebruiken anderen in het netwerk ook ROS 2, kies dan samen een ander getal tussen 1 en 101. Voer op **beide** computers uit:

```bash
echo "export ROS_DOMAIN_ID=0" >> ~/.bashrc
echo "export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET" >> ~/.bashrc
source ~/.bashrc
```

Controleer daarna de verbinding. Start op de Raspberry Pi:

```bash
ros2 run demo_nodes_py talker
```

En op de development-computer:

```bash
ros2 run demo_nodes_py listener
```

Zie je `I heard: ...`, dan werkt het netwerk. Ontbreekt het programma, installeer dan `ros-jazzy-demo-nodes-py`.

### Als de computers elkaar niet vinden

Veel school- en bedrijfsnetwerken blokkeren multicast. Geef dan op beide computers het IP-adres van de **andere** computer op (opvragen met `hostname -I`):

```bash
export ROS_STATIC_PEERS=<ip_adres_andere_computer>
```

Staat er een firewall aan (`sudo ufw status`), laat de andere computer dan toe:

```bash
sudo ufw allow from <ip_adres_andere_computer>
```

Sommige wifi-netwerken blokkeren al het verkeer tussen deelnemers. Gebruik dan een netwerkkabel of een eigen router.

## Beelden en bandbreedte

Ongecomprimeerde beelden van 640x400 bij 30 fps vragen ongeveer 184 Mbit/s. Dat is te veel voor de meeste wifi-verbindingen. Daarom worden de beelden met `mode:=camera` ook als JPEG gepubliceerd, op een topic met de toevoeging `/compressed`, bijvoorbeeld `/camera/rgb/compressed`. Met `mode:=rviz` gebruikt RViz automatisch deze topics.

Wil je toch ongecomprimeerde beelden, bijvoorbeeld via een netwerkkabel, geef dan op **beide** computers mee:

```bash
image_transport:=raw
```

Hapert het beeld nog, verlaag dan de framerate op de Raspberry Pi:

* `depthai_template.launch.py`: `fps:=10.0`
* `spatial_detector.launch.py`: `fps` in `config/spatial_detector.yaml`
* tracking en pose-estimatie: `fps_limit:=10`

:::{tip}
Met `mode:=rviz` opent RViz een tijdelijke kopie van de configuratie. Heb je in RViz iets aangepast, sla dit dan op met **File > Save Config As** en start de volgende keer met `rviz_config:=/pad/naar/mijn_config.rviz`.
:::

### Alleen detecties, geen beelden

Heb je op de development-computer alleen de resultaten nodig, geef dan op de **Raspberry Pi** `detections_only:=true` mee:

```bash
ros2 launch my_depthai_python spatial_detector.launch.py mode:=camera detections_only:=true
```

De beeldtopics (RGB, diepte, camera-info en `/compressed`) worden dan niet aangemaakt. Dit blijft over:

| Launchfile | Resultaten |
|---|---|
| `spatial_detector.launch.py` | `/spatial_detections` |
| `kalman_tracking.launch.py` | `/kalman_tracking/tracklets` en `/kalman_tracking/markers` |
| `hand_pose.launch.py`, `human_pose.launch.py`, `animal_pose.launch.py` | `/<naam>/landmarks` en `/<naam>/markers`, bijvoorbeeld `/hand_pose/landmarks` |

De TF en het cameramodel blijven ook beschikbaar. RViz start je zoals altijd met `mode:=rviz`; de beeldvensters blijven leeg.

* `spatial_detector.launch.py` publiceert zelf geen markers. Start op de Raspberry Pi ook `publish_tf.launch.py` om de posities van de objecten als TF in RViz te zien.
* `pointcloud_from_images.launch.py` heeft beelden nodig en werkt niet samen met `detections_only:=true`.
* `depthai_template.launch.py` publiceert alleen beelden en heeft dit argument niet.

## Hulpprogramma's

Start de [hulpprogramma's](tools.md) op de Raspberry Pi. De pointcloud-node gebruikt ongecomprimeerde beelden, die dan niet over het netwerk hoeven:

```bash
ros2 launch my_depthai_python pointcloud_from_images.launch.py
ros2 launch my_depthai_python publish_tf.launch.py
```

De pointcloud zelf wordt niet gecomprimeerd en vraagt veel bandbreedte. Verhoog `pixel_step` in `config/pointcloud_from_images.yaml` om hem kleiner te maken.

## Problemen oplossen

| Probleem | Controleer |
|---|---|
| RViz toont niets | Zie je de topics met `ros2 topic list` op de development-computer? Zo niet, zie "Netwerk instellen" hierboven |
| Wel topics, geen beeld | Gebruik op beide computers dezelfde waarde voor `image_transport`. Test met `ros2 topic hz /camera/rgb/compressed` |
| Geen beeldtopics | Is de camerakant gestart met `detections_only:=true`? |
| Geen cameramodel in RViz | Is `my_depthai_descriptions` op de development-computer gebouwd en gesourced? |
| Fouten over TF-tijden | De klokken lopen niet gelijk. Controleer op beide computers `timedatectl` op `System clock synchronized: yes` |
