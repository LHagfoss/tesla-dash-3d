//! Stable Diffusion's UNet for two pictures at once, after Difix3D's
//! "mv_unet": in every self-attention the second picture's tokens (a real
//! photograph from nearby) sit next to the first's, so the first takes
//! after it.
//!
//! The three files are candle-transformers 0.11.1's (MIT OR Apache-2.0),
//! with that one change in `BasicTransformerBlock::forward`.
#![allow(dead_code, clippy::all)]

mod attention;
pub mod unet_2d;
mod unet_2d_blocks;
