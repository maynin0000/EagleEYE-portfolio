"""Small window autoencoder; TCN blocks inspired by Bai et al. (2018).

Original implementation. The encoder is causal; the window decoder is not a
per-timestep causal predictor: it reconstructs an already observed whole window.
"""
from dataclasses import asdict, dataclass

import torch
from torch import nn
from torch.nn import functional as F

FEATURES = ("d", "v_long", "v_lat", "a_long", "a_lat", "heading_error", "lane_curvature")
UNITS = ("m", "m/s", "m/s", "m/s^2", "m/s^2", "rad", "1/m")
BEHAVIORS = ("straight", "left_turn", "right_turn", "left_lane_change", "right_lane_change")


@dataclass(frozen=True)
class ModelConfig:
    timesteps: int = 25
    hidden: int = 32
    latent: int = 16
    kernel_size: int = 3
    dilations: tuple[int, ...] = (1, 2, 4, 8)
    dropout: float = 0.1

    def __post_init__(self):
        if self.timesteps != 25 or self.hidden < 1 or self.latent < 1:
            raise ValueError("Expected 25 timesteps and positive hidden/latent sizes")
        if self.kernel_size < 2 or not self.dilations or any(d < 1 for d in self.dilations):
            raise ValueError("Invalid convolution configuration")
        if not 0 <= self.dropout < 1:
            raise ValueError("dropout must be in [0, 1)")
        if self.receptive_field < self.timesteps:
            raise ValueError("Encoder receptive field must cover the whole window")

    @property
    def receptive_field(self):
        return 1 + 2 * (self.kernel_size - 1) * sum(self.dilations)


class CausalConv(nn.Module):
    def __init__(self, incoming, outgoing, kernel, dilation):
        super().__init__()
        self.left = (kernel - 1) * dilation
        self.conv = nn.Conv1d(incoming, outgoing, kernel, dilation=dilation)

    def forward(self, x):
        return self.conv(F.pad(x, (self.left, 0)))


class ResidualBlock(nn.Module):
    def __init__(self, incoming, outgoing, config, dilation):
        super().__init__()
        self.layers = nn.Sequential(
            CausalConv(incoming, outgoing, config.kernel_size, dilation),
            nn.ReLU(), nn.Dropout1d(config.dropout),
            CausalConv(outgoing, outgoing, config.kernel_size, dilation),
            nn.ReLU(), nn.Dropout1d(config.dropout),
        )
        self.skip = nn.Conv1d(incoming, outgoing, 1) if incoming != outgoing else nn.Identity()

    def forward(self, x):
        return F.relu(self.layers(x) + self.skip(x))


class TCNAutoencoder(nn.Module):
    def __init__(self, config=None):
        super().__init__()
        self.config = config or ModelConfig()
        c = self.config
        self.encoder = nn.Sequential(*[
            ResidualBlock(7 if i == 0 else c.hidden, c.hidden, c, dilation)
            for i, dilation in enumerate(c.dilations)
        ])
        self.bottleneck = nn.Sequential(nn.Linear(c.hidden, c.latent), nn.Tanh())
        self.decoder = nn.Sequential(nn.Linear(c.latent, c.hidden), nn.ReLU(),
                                     nn.Linear(c.hidden, c.timesteps * 6))
        self.behavior_head = nn.Linear(c.latent, len(BEHAVIORS))

    def forward(self, x):
        if x.ndim != 3 or tuple(x.shape[1:]) != (25, 7) or x.shape[0] == 0:
            raise ValueError("Expected nonempty [batch, 25, 7]")
        if not x.is_floating_point() or not torch.isfinite(x).all():
            raise ValueError("Input must contain finite floating point features")
        encoded = self.encoder(x.transpose(1, 2))[:, :, -1]
        latent = self.bottleneck(encoded)
        return self.decoder(latent).reshape(-1, 25, 6), self.behavior_head(latent)


def training_loss(reconstruction, logits, inputs, labels, behavior_weight=0.2):
    """-1 denotes missing behavior labels, never a made-up straight label."""
    if labels.shape != (inputs.shape[0],) or ((labels < -1) | (labels > 4)).any():
        raise ValueError("Behavior labels must be -1 or 0..4")
    rec = F.huber_loss(reconstruction, inputs[:, :, :6])
    labeled = labels >= 0
    auxiliary = F.cross_entropy(logits[labeled], labels[labeled]) if labeled.any() else logits.sum() * 0
    return rec + behavior_weight * auxiliary, rec


def config_dict(model):
    return asdict(model.config)
