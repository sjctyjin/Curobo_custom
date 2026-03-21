"""
RTX 5090 Blackwell workaround for LeRobot ACT training.

Problem: cublasSgemmStridedBatched is broken in PyTorch 2.10+cu128 on RTX 5090.
Fix: Monkey-patch nn.MultiheadAttention to use F.scaled_dot_product_attention (SDPA)
     which uses Flash Attention kernels instead of cuBLAS.
"""
import torch
import torch.nn as nn
import torch.nn.functional as F


def _sdpa_mha_forward(self, query, key, value, key_padding_mask=None,
                       need_weights=False, attn_mask=None,
                       average_attn_weights=True, is_causal=False):
    """Replace legacy MHA with SDPA-based implementation.
    Handles both batch_first=True and batch_first=False (default) formats.
    """
    # Handle batch_first: convert to (batch, seq, embed) for processing
    if not getattr(self, 'batch_first', False):
        query = query.transpose(0, 1)  # (S, B, E) -> (B, S, E)
        key = key.transpose(0, 1)
        value = value.transpose(0, 1)

    B, T_q, E = query.shape
    _, T_k, _ = key.shape
    head_dim = E // self.num_heads

    # Project Q, K, V
    if self.in_proj_weight is not None:
        # Combined projection
        w_q, w_k, w_v = self.in_proj_weight.chunk(3)
        b_q, b_k, b_v = (self.in_proj_bias.chunk(3) if self.in_proj_bias is not None
                          else (None, None, None))
        q = F.linear(query, w_q, b_q)
        k_proj = F.linear(key, w_k, b_k)
        v_proj = F.linear(value, w_v, b_v)
    else:
        q = F.linear(query, self.q_proj_weight)
        k_proj = F.linear(key, self.k_proj_weight)
        v_proj = F.linear(value, self.v_proj_weight)

    # Reshape to (B, num_heads, seq_len, head_dim)
    q = q.view(B, T_q, self.num_heads, head_dim).transpose(1, 2)
    k_proj = k_proj.view(B, T_k, self.num_heads, head_dim).transpose(1, 2)
    v_proj = v_proj.view(B, T_k, self.num_heads, head_dim).transpose(1, 2)

    # Build attention mask for SDPA
    sdpa_mask = None
    if key_padding_mask is not None:
        # key_padding_mask: (B, T_k) where True = ignore
        # SDPA expects: (B, 1, 1, T_k) or (B, num_heads, T_q, T_k)
        # where -inf = ignore, 0 = attend
        sdpa_mask = torch.zeros(B, 1, 1, T_k, dtype=q.dtype, device=q.device)
        sdpa_mask.masked_fill_(key_padding_mask.unsqueeze(1).unsqueeze(2), float('-inf'))

    if attn_mask is not None:
        if attn_mask.dtype == torch.bool:
            am = torch.zeros_like(attn_mask, dtype=q.dtype)
            am.masked_fill_(attn_mask, float('-inf'))
            attn_mask = am
        if sdpa_mask is None:
            sdpa_mask = attn_mask
        else:
            sdpa_mask = sdpa_mask + attn_mask

    # Use SDPA (Flash Attention) - works on RTX 5090!
    dropout_p = self.dropout if self.training else 0.0
    attn_output = F.scaled_dot_product_attention(
        q, k_proj, v_proj,
        attn_mask=sdpa_mask,
        dropout_p=dropout_p,
        is_causal=is_causal,
    )

    # Reshape back: (B, num_heads, T_q, head_dim) -> (B, T_q, E)
    attn_output = attn_output.transpose(1, 2).contiguous().view(B, T_q, E)

    # Output projection
    attn_output = self.out_proj(attn_output)

    # Convert back to sequence-first if needed
    if not getattr(self, 'batch_first', False):
        attn_output = attn_output.transpose(0, 1)  # (B, S, E) -> (S, B, E)

    return attn_output, None


# Apply monkey-patch
nn.MultiheadAttention.forward = _sdpa_mha_forward
print("🔧 RTX 5090 fix applied: MHA now uses SDPA (Flash Attention)")

# Run lerobot training
from lerobot.scripts.lerobot_train import main
main()
