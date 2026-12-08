# Mapas

O Nav2 (`launch/nav2_galpao.launch.py`) usa `maps/galpao.yaml` + `maps/galpao.pgm`.

Para criá-lo, siga a seção "Mapeamento do galpão" do README principal e
salve com:

```bash
ros2 run nav2_map_server map_saver_cli -f "$REPO/maps/galpao" --ros-args -p use_sim_time:=true
```

Depois rode `colcon build` para instalar o mapa no pacote. O mapa precisa ser
feito com o robô nascendo em `HOME` (0, 0) virado para +x, para que o frame
`map` coincida com o frame `world` das estações.
