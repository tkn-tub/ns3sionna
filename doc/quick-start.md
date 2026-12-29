# Quick start for ns3sionna

Build the module in ns-3.40 and run a 2×2 Wi-Fi link with live ray tracing.
The commands use Bash and work from a writable directory on Linux.

## 1. Install the build dependencies

On Ubuntu 24.04, install the following packages. On other distributions,
use the equivalent C++ compiler, CMake, Ninja, ZeroMQ and cppzmq,
Protobuf library and compiler, Eigen, and LLVM packages. Use Python 3.11
or newer with virtual environment support.

```bash
sudo apt update
sudo apt install -y build-essential cmake ninja-build git curl bzip2 \
  pkg-config patch libzmq3-dev cppzmq-dev libprotobuf-dev protobuf-compiler \
  libeigen3-dev libboost-dev llvm python3 python3-venv
```

## 2. Download ns-3.40 and clone the module

Download the archive from the [official ns-3.40 release page](https://www.nsnam.org/releases/ns-3-40/).
The repository belongs in the ns-3 source tree under `contrib/sionna`.

```bash
mkdir -p "$HOME/ns3-workspace"
cd "$HOME/ns3-workspace"
curl --fail --location --remote-name https://www.nsnam.org/releases/ns-allinone-3.40.tar.bz2
tar -xjf ns-allinone-3.40.tar.bz2
cd ns-allinone-3.40/ns-3.40
git clone https://github.com/tkn-tub/ns3sionna.git contrib/sionna
```

## 3. Build the examples and generate the bindings

Run the following from the `ns-3.40` directory. CMake applies or verifies
the ns-3.40 patches and generates the C++ and Python Protobuf bindings.

```bash
./ns3 configure --enable-examples --enable-tests \
  --enable-modules=sionna,wifi,internet,applications,buildings,lte
cmake --build cmake-cache --parallel 4
```

## 4. Set up the Python environment

The CPU setup uses Mitsuba's LLVM backend. For CUDA, use `requirements.txt`
in the same directory in place of `requirements_cpuonly.txt` and install a
compatible NVIDIA driver. The import check reports the selected variant.
Expect `llvm_ad_mono_polarized` on CPU or `cuda_ad_mono_polarized` on CUDA.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r contrib/sionna/model/ns3sionna/requirements_cpuonly.txt
python contrib/sionna/model/ns3sionna/tests/test_imports.py
```

## 5. Start the ROUTER and dashboard

In the terminal with `.venv` active, run this from the ns-3.40 root. The
ROUTER starts an isolated ray-tracing worker when the ns-3 client connects.

```bash
python -u contrib/sionna/model/ns3sionna/ns3sionna_router.py \
  --bind tcp://127.0.0.1:5555 --rt-fast --dashboard --dashboard-port 8080
```

Wait for `Sionna ROUTER ready at tcp://127.0.0.1:5555`. Open the
[live dashboard](http://127.0.0.1:8080) in a browser. On a remote Linux host,
forward port 8080 with `ssh -L 8080:127.0.0.1:8080 user@host`. Once the
client connects, you can watch request counts, ray-tracing latency, computed
links, path loss and scene positions update as the simulation advances.
Scene outlines use the optional `trimesh` package. Install it in the same
environment with `python -m pip install trimesh` if it is missing.

## 6. Run a live Wi-Fi example

In a second terminal at the ns-3.40 root, start a 2×2 SU-MIMO TCP link in
the bundled `simple_room` scene. The simulation runs for five virtual
seconds. The console reports TCP goodput and the results directory contains
throughput and SNR CSVs.

```bash
cd "$HOME/ns3-workspace/ns-allinone-3.40/ns-3.40"
bash contrib/sionna/examples/example-sumimo-sionna.sh \
  --serverUrl=tcp://127.0.0.1:5555 --antennas=2 --simTime=5 --snr=true
ls results/example-sumimo-sionna/
```

The dashboard retains the completed session while the ROUTER is running.
Stop the ROUTER with Ctrl+C when finished.

[SISO and MIMO tutorial](tutorial.md) · [Dashboard reference](dashboard.md) ·
[Docker](../docker/docker_howto.md) · [Singularity](../singularity/singularity_howto.md)
