
# Installation Guide

## 1. Prerequisites

Before starting, make sure you have:

- Python-compatible operating system (Linux, Windows, or macOS)
- Miniconda or Anaconda installed
- Git installed

## 2. Clone the Repository

```bash
git clone <REPOSITORY_URL>
cd pybullet-robotics-tutorial
```

Replace `<REPOSITORY_URL>` with the actual repository URL.

## 3. Create the Conda Environment

Create the environment using the provided configuration:

```bash
conda env create -f environment.yml
```

This installs Python and all required dependencies.

## 4. Activate the Environment

```bash
conda activate pybullet-tutorial
```

## 5. Verify the Installation

Run:

```bash
python -c "import pybullet, numpy, matplotlib; print('Installation successful!')"
```

If the installation is successful, you should see:

```text
Installation successful!
```

## 6. Deactivate the Environment

When finished working:

```bash
conda deactivate
```

## Updating the Environment

If dependencies are changed in `environment.yml`, update the existing environment with:

```bash
conda env update -f environment.yml --prune
```

