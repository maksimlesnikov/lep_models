Модель ЛЭП для Gazebo

Макет ЛЭП: 3 опоры, 12 изоляторов, 2 пролёта по 4 провода.
Проверено на Ubuntu 24.04, Gazebo Harmonic (gz-sim 8).

Файлы
- gen_insulator.py - подвесной изолятор 0,15 x 0,1 м, цвета black / brown / red
- gen_tower.py - решётчатая опора (высота 1,5 м, основание 0,6 x 0,6 м, верх 0,2 x 0,2 м, траверсы на 1,2 и 0,9 м, размах консолей 1,2 м, синяя табличка 0,2 x 0,2 м на лицевой стороне)
- gen_world.py - генератор мира: расставляет опоры, изоляторы и провода
- tower.sdf, insulator_*.sdf, world.sdf - результат работы скриптов

Установка (Ubuntu 24.04)

1. Установить Git и вспомогательные программы:

```bash
sudo apt-get update
sudo apt-get install -y git curl lsb-release gnupg
```

2. Установить Gazebo Harmonic:

```bash
sudo curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt-get update
sudo apt-get install -y gz-harmonic
```

Запуск

```bash
git clone https://github.com/maksimlesnikov/lep_models.git
cd lep_models
python3 gen_world.py
gz sim -r world.sdf
```

Генерация мира
Положения опор, направление линии и цвета изоляторов случайные.
- `python3 gen_world.py` - новый случайный мир
- `python3 gen_world.py --seed 42` - повторить конкретный мир
- reference.json - эталонное описание для проверки (ROS-нода его не читает)
- wires.json - схема проводов для веб-приложения
- Размер зоны карты задаётся MAP_X и MAP_Y в начале gen_world.py

Нумерация изоляторов
Смотрим на лицевую сторону (синяя табличка): 1 - верхний правый, 2 - верхний левый, 3 - нижний левый, 4 - нижний правый.
Провода соединяют нижние концы изоляторов с одинаковыми номерами соседних опор: 1-1, 2-2, 3-3, 4-4.

## Симулятор Клевера (образ clover-devel v1.4, VMware)

```bash
cd ~
git clone https://github.com/maksimlesnikov/lep_models.git
cd lep_models
export LANG=C.UTF-8 LC_ALL=C.UTF-8
bash sim/setup.sh
```

`setup.sh` создаёт карту ArUco 14 x 14 м, добавляет фронтальную камеру (/front_camera/image_raw, TF front_camera_optical),
включает навигацию по карте и генерирует случайный мир (`bash sim/setup.sh --seed 42` повторяет мир).

Во всех терминалах перед запуском: `export LANG=C.UTF-8 LC_ALL=C.UTF-8`

Терминал 1:

```bash
roslaunch clover_simulation simulator.launch
```

Терминал 2 (веб-панель, кнопка «Старт» запускает sim/mission.py), открыть http://localhost:8000:

```bash
python3 ~/lep_models/sim/web.py
```

Терминал 3:

```bash
rostopic echo /insulators
```

Тип сообщения /insulators: std_msgs/String с JSON (tower_id, x, y, number, color, state).

Миссия: поиск опор по синей табличке с фронтальной камеры, облёт по порядку вдоль линии, определение цветов изоляторов, возврат в точку (0, 0) и посадка. reference.json нода не читает.
ВИДЕО ПРИМЕР: https://drive.google.com/file/d/1F1s9ZqBOzziHJ4QVRpNFO_wBzbbHo_ef/view?usp=sharing
