# Simulator assets

仿真运行时只读取 `usd/`：

```text
usd/
  manifest.json
  bowl/bowl.usd
  yellow_cube/yellow_cube.usd
  zucchini/zucchini.usd
```

每个类别目录还可能包含 Isaac Lab 为 instanceable mesh 生成的辅助 USD，以及最终 USD 实际引用的纹理。这些都是运行时依赖，应与主 USD 一起提交。

OBJ、MTL、FBX、GLB、STL、Blend 和原始纹理只是一次性转换输入，均被 `simulator/.gitignore` 排除，不会进入普通 clone。转换脚本读取以下本地 OBJ：

```text
bowl/bowl-obj/bowl.obj
yellow_cube/yellow_cube-obj/yellow_cube.obj
zucchini/zucchini-obj/zucchini.obj
```

在安装 Isaac Sim 5.1 / Isaac Lab 2.3.2 的 Python 环境中执行：

```bash
cd simulator
python assets/convert_to_usd.py --headless --force
```

脚本会添加刚体、质量和 convex-hull 碰撞属性，把 USD 引用到的纹理复制到对应输出目录并改成相对路径，最后写入 `usd/manifest.json`。确认仿真正常后，只需提交 `assets/usd/`、转换脚本和本说明；本地源格式可以自行归档或删除。
