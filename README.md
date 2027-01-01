# vCortex

vCortex turns a point-cloud map of a building into a digital twin: walls, rooms and objects.
A C++ backend cleans the map and reasons about its geometry (the **model**), then writes the
result in several formats (the **formats**: twin JSON, DXF, PLY). A Vue
frontend shows the raw cloud and the twin side by side, live, and downloads every format.

Any source that speaks the ingest protocol can feed it. The first one is the Unitree Go2
bridge, which lives in the robot repository.

## Layout

```
compose.yaml            backend + frontend
backend/                C++17, CMake, no ROS
  CMakeLists.txt        targets: vcortex_core, vcortex_io, vcortex, vcortex_tests
  config/model.jsonc    every setting of the model, with comments
  schema/               JSON contracts: the twin and the API answers
  include/vcortex/      entities/ model/ app/ io/
  src/                  the .cpp files, same folders as include/, plus main.cpp
frontend/               Vue 3 + TypeScript + Vite, TresJS (three.js)
  Caddyfile             serves the app, forwards /api, /ws and (over TLS) /ingest to the backend
data/                   saved maps for offline mode (not in git)
```

The backend follows Clean Architecture: `entities` depends on the standard library and Eigen only,
`model` adds PCL algorithms, `app` keeps the state with no network, files or threads,
`io/formats` and `io/web/messages` add nlohmann/json, and only the rest of `io` knows about Crow,
files and threads.

## Run

```sh
cp .env.example .env            # then set VCORTEX_INGEST_TOKEN (required)
docker compose up --build       # or: podman compose up --build
```

Open <http://localhost:8081>. The robot bridge connects to port 8443 (`/ingest`, over TLS).

## Develop

Backend, natively on Fedora. Fedora's `pcl-devel` pulls in VTK and Qt (about 2 GiB), so build
the few PCL modules we use once, with the same options as `backend/Dockerfile`:

```sh
sudo dnf install json-devel asio-devel flann-devel lz4-devel ninja-build clang-tools-extra

# PCL 1.15.1 into ~/.local/opt/pcl. Fedora ships Eigen 5, which PCL 1.15.1 rejects by version
# number only: apply Fedora's own patch (pcl-1.15.1-eigen5.patch from the pcl source RPM) first.
cmake -S pcl-1.15.1 -B pcl-build -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX=$HOME/.local/opt/pcl -DPCL_FLANN_REQUIRED_TYPE=SHARED \
  <the -DPCL_* -DWITH_* -DBUILD_* options from backend/Dockerfile>
cmake --build pcl-build && cmake --install pcl-build

cd backend
cmake --preset dev              # writes build/compile_commands.json for clangd (Zed: .zed/)
cmake --build --preset dev
VCORTEX_INGEST_TOKEN=$(openssl rand -hex 16) build/vcortex --config config/model.jsonc
```

Frontend, with hot reload. Vite forwards `/api` and `/ws` to `localhost:9002`
(override with `VCORTEX_BACKEND`):

```sh
cd frontend
npm install
npm run dev
```

After a change to a schema in `backend/schema/`, run `npm run generate-types` in
`frontend/` to rebuild the types in `src/types/`.

The rule for comments is in [CONTRIBUTING.md](CONTRIBUTING.md).

## Images

| Image                 | Base                                        | Contents                                                          |
| --------------------- | ------------------------------------------- | ----------------------------------------------------------------- |
| `vcortex-backend`     | `gcr.io/distroless/static-debian13:nonroot` | one static binary (PCL built from source without VTK) + `config/` |
| `vcortex-frontend`    | `gcr.io/distroless/static-debian13:nonroot` | the Caddy binary + the built app                                  |
| `vcortex-certificate` | `caddy:2-alpine`                            | `openssl`; runs once to make the certificate of port 8443         |

All run as a non-root user, with a read-only root file system and every Linux capability dropped
(see `compose.yaml`). The first two have no shell.

## License

GPL-3.0. See `LICENSE`.
