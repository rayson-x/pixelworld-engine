# pixelworld-engine

A world for [Godot](https://godotengine.org) in which everything is made of something. Ground, water, grass, trees,
stones, houses and people follow the same few rules: they get hot, wet, charged and pushed, and past a line in one table
they turn into something else — wood burns to char, sand melts to glass, a beam snaps, a pond freezes. What they have
turned into goes on following the rules, so one thing leads to the next without anybody having written it down.

[中文说明](#中文说明)

## What is in it

- **Stuff is data.** 39 materials in [`content/stuff.toml`](content/stuff.toml). A new one is a new row, not new code.
- **Things break where they are hit.** Parts are cut up into voxels where they are damaged; what is no longer held up
  sags, tears off and falls, and the rubble stays what it was made of.
- **Buildings carry their weight.** Which joint gives way is worked out from what stands on it.
- **Heat, water, electricity, wind and smoke** move between everything that touches, and through the air.
- **Ground that can be dug, tunnelled, lifted and flooded**, rivers and dams, melts, mud, snow, weather and lightning.
- **The same calls always give the same world.** A session can be recorded and played again.

The rules are plain Rust (`world/`) and know nothing of Godot. `bridge/` is the GDExtension: two nodes, `World` and
`Thing`.

## Try it

You need Rust and Godot 4.6 or later (made with 4.8).

```sh
./build.sh                                        # the library for this machine
mkdir -p example/addons && cp -R addon/pixelworld example/addons/
godot --headless --path example --import          # once, so that Godot knows it (the error it prints is of before)
godot --path example
```

A hut beside a pond: throw iron balls at it, heat it, flood it, strike it with lightning, blow it up.
[`example/main.gd`](example/main.gd) is all there is to it.

## Use it in your game

Copy `addon/pixelworld` with its `bin/` folder into your project's `addons/`. Then:

```gdscript
var w := World.new()
w.cells = Vector2i(128, 128)                 # half a metre each
add_child(w)
w.set_height(heights)                        # metres, one per cell
w.lay(&"soil", &"dirt", amounts)
w.lay(&"cover", &"grass", amounts)

var post := Thing.new()                      # everything else is a Thing
post.stuff = &"wood"
post.size = Vector3(0.2, 3.0, 0.2)
post.held = true                             # joined to whatever it touches
post.position = Vector3(20, 1.2, 20)
w.add_child(post)

w.begin()
w.give(&"heat", post.position, 0.5, 400.0)   # kilojoules; the rest is up to the world
```

To draw it, read `w.near()` and `w.thing()` for a few things as the example does, `w.frame()` for thousands of them, and
`w.texture()` for the ground. Every function says what it does above its `#[func]` in
[`bridge/src/lib.rs`](bridge/src/lib.rs). [`WORLD.md`](WORLD.md) (in Chinese) tells how the world is worked out: the rules, what
there is in it, the order of a step, its limits, which call is for what, and how to add to it.

## Other platforms

```sh
./build.sh macos windows android ios
```

The head of [`build.sh`](build.sh) says what each of them needs. Windows needs a processor with AVX2 (since about 2013).

## Licence

MIT, see [LICENSE](LICENSE). What it is built with is listed in [THIRD-PARTY.md](THIRD-PARTY.md); godot-rust is under
MPL-2.0.

---

## 中文说明

给 Godot 用的一个世界：地、水、草、树、石头、房子、人，全都是有材料的东西，守同样几条规则。会被加热、打湿、通电、受力，过了材料表里的线
就变成别的：木头烧成炭，沙子化成玻璃，梁断了，池塘结了冰。变成的东西接着守规则，所以一件事会引出下一件，没有一步是单写的。

- **材料是数据**：`content/stuff.toml` 里 39 种，加一种就是加一行，不用改代码。
- **打哪儿碎哪儿**：零件被打到的地方切成体素；没人托着的先耷拉、再撕开、再掉下来，碎了还是原来的料。
- **房子自己称重**：哪一处先断，是按它上面压着多少算出来的。
- **热、水、电、风、烟**在挨着的东西之间、在空气里传。
- **地能挖、能打洞、能掀起来、能淹**，还有河、坝、铁水、泥、雪、天气和雷。
- **同样的操作永远得到同样的世界**：玩过的一局能录下来重放。

`world/` 是纯 Rust 的规则，不认识 Godot；`bridge/` 是接进 Godot 的一层，只有 `World` 和 `Thing` 两个节点。世界怎么算、哪个函数做什么、怎么往里加，见 [`WORLD.md`](WORLD.md)。

先跑 `./build.sh` 编出这台机器用的库，把 `addon/pixelworld` 拷进 `example/addons/`，先 `godot --headless --path example --import` 一次（它报的那句错是登记之前的），再 `godot --path example` 就能玩小样：一座小屋、
一个池塘，拿铁球砸、加热、泼水、落雷、爆炸。用到自己的游戏里，把 `addon/pixelworld`（连同 `bin/`）拷进工程的 `addons/` 就行，用法见上面那段代码。
