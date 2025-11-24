# 训练自定义动作

## Environment Setup

```bash
conda create -n humanoid python=3.8
conda activate humanoid
pip3 install torch==1.10.0+cu113 torchvision==0.11.1+cu113 torchaudio==0.10.0+cu113 -f https://download.pytorch.org/whl/cu113/torch_stable.html
git clone git@github.com:jimazeyu/exbody2.git
cd exbody2
# Download the Isaac Gym binaries from https://developer.nvidia.com/isaac-gym 
cd isaacgym/python && pip install -e .
cd ~/exbody2/rsl_rl && pip install -e .
cd ~/exbody2/legged_gym && pip install -e .
pip install "numpy<1.24" pydelatin wandb tqdm opencv-python ipdb pyfqmr flask dill gdown
```

## Dataset Preparation


1. Use motion_gen to convert AMASS data into .npy motions.
2. Place the output .npy files into ASE/ase/poselib/data/g1_retarget_npy/.
3. Follow [Expressive Humanoid](https://github.com/chengxuxin/expressive-humanoid) to generate key points.

## Usage

### Train Teacher Model

```bash
python train.py --task g1_mimic_priv 000-00-some_description --motion_name motions_dance_release.yaml --device cuda:0 --entity WANDB_ENTITY
```

### Train Student Model

```bash
python train.py --task g1_mimic_priv_distill 000-01-student_description --motion_name motions_dance_release.yaml --device cuda:0 --entity WANDB_ENTITY --resume --resumeid 000-00
```

### Play Teacher Policy

```bash
python play_priv.py --task g1_mimic_priv 000-00 --motion_name motions_dance_release.yaml --device cuda:0
```

### Play Student Policy

```bash
python play_priv.py --task g1_mimic_priv_distill 000-01 --motion_name motions_dance_release.yaml --device cuda:0
```

`motions_dance_release.yaml` corresponds to `motions_dance_release.pkl`, which contains 8 example dance motions. These are preprocessed and included in the repo for direct training and testing. 
Warning: the example dancing motions are not easy, you may need really good g1 to try. I suggest you start with simple motions!!!