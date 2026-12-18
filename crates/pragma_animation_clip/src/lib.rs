//! Raw and compressed clips bound to a skeleton at import. Times are seconds.
//! Sampling takes an interval so markers and displacement survive a loop boundary.
#![forbid(unsafe_code)]

mod compression;
mod playback;
mod track;
pub use compression::*;

pub use playback::{AdditiveClip, AnimEvent, Events};
use pragma_animation_core::{AnimationError, AnimationError::*, Local, Skeleton, math};
use std::collections::BTreeSet;
use track::Channel;
pub use track::{Curve, Interpolation, Track, Values};

type Result<T> = std::result::Result<T, AnimationError>;

/// Which part of a top-level TRS node drives the character.
#[derive(Clone, Copy, Debug, Default)]
pub enum Extraction {
    /// Keep all channels in the pose.
    #[default]
    None,
    /// Translation and yaw about +Y.
    TranslationYaw(usize),
    /// Translation alone.
    Translation(usize),
    /// All six rigid degrees of freedom.
    Rigid(usize),
}

impl Extraction {
    fn node(self) -> Option<usize> {
        match self {
            Self::None => None,
            Self::TranslationYaw(n) | Self::Translation(n) | Self::Rigid(n) => Some(n),
        }
    }
}

/// Input to [Clip::import]. Root selectors use document indices.
#[derive(Clone, Debug, Default)]
pub struct Source {
    /// Local channels from a decoded animation.
    pub tracks: Vec<Track>,
    /// Additional scalar channels in pose order.
    pub curves: Vec<Curve>,
    /// Markers, with source order breaking ties.
    pub markers: Vec<AnimEvent>,
    /// Repeat at the last key or marker. A static clip holds its only value.
    pub looping: bool,
    /// Select a root explicitly for extraction.
    pub extraction: Extraction,
}

/// Validated channels in document order with targets resolved to pose slots.
#[derive(Clone, Debug)]
pub struct Clip {
    skeleton: Skeleton,
    channels: Vec<(usize, Channel)>,
    curves: Vec<(u32, Channel)>,
    markers: Vec<AnimEvent>,
    looping: bool,
    length: f32,
    root: Option<usize>,
    root_channels: Vec<usize>,
    extraction: Extraction,
}

impl Clip {
    /// Bind one skin. Unrelated channels still contribute to the document duration.
    /// The limits are 16 384 tracks, 1024 curves, a million keys and 4096 markers.
    pub fn import(skeleton: &Skeleton, source: Source) -> Result<Self> {
        let Source {
            tracks,
            curves,
            mut markers,
            looping,
            extraction,
        } = source;
        if tracks.len() > 16384 || curves.len() > 1024 || markers.len() > 4096 {
            return Err(Limit("clip channels"));
        }
        let keys = tracks
            .iter()
            .map(|t| t.times.len())
            .chain(curves.iter().map(|c| c.times.len()))
            .fold(0usize, usize::saturating_add);
        if keys > 1_000_000 {
            return Err(Limit("keys"));
        }
        let root = if let Some(n) = extraction.node() {
            let i = skeleton.joint(n)?.ok_or(Invalid("motion node"))?;
            if !matches!(skeleton.rest().get(i), Some(Local::Trs(_)))
                || skeleton.parents().get(i) != Some(&None)
            {
                return Err(Invalid("motion root"));
            }
            Some(i)
        } else {
            None
        };
        let mut length = 0f32;
        let mut channels = Vec::new();
        let mut root_channels = Vec::new();
        let mut seen = BTreeSet::new();
        for t in tracks {
            let node = t.node;
            let joint = skeleton.joint(node)?;
            let c = t.build()?;
            if !seen.insert((node, c.property())) {
                return Err(Invalid("duplicate property"));
            }
            length = length.max(c.end());
            if let Some(i) = joint {
                if !matches!(skeleton.rest().get(i), Some(Local::Trs(_))) {
                    return Err(Invalid("fixed target"));
                }
                if root == Some(i) {
                    root_channels.push(channels.len());
                }
                channels.push((i, c));
            }
        }
        let mut scalars = Vec::new();
        let mut ids = BTreeSet::new();
        for curve in curves {
            let id = curve.id;
            if !ids.insert(id) {
                return Err(Invalid("duplicate curve"));
            }
            let c = curve.build()?;
            length = length.max(c.end());
            scalars.push((id, c));
        }
        for marker in &markers {
            if !marker.time.is_finite() || marker.time < 0. {
                return Err(Invalid("marker"));
            }
            length = length.max(marker.time);
        }
        markers.sort_by(|a, b| a.time.total_cmp(&b.time));
        Ok(Self {
            skeleton: skeleton.clone(),
            channels,
            curves: scalars,
            markers,
            looping,
            length,
            root,
            root_channels,
            extraction,
        })
    }
    /// Skeleton used to bind the channels.
    pub fn skeleton(&self) -> &Skeleton {
        &self.skeleton
    }

    /// Curve identifiers in pose order.
    pub fn curve_ids(&self) -> impl ExactSizeIterator<Item = u32> + '_ {
        self.curves.iter().map(|(id, _)| *id)
    }

    /// Duration in seconds.
    pub fn length(&self) -> f32 {
        self.length
    }
    /// Whether playback wraps.
    pub fn looping(&self) -> bool {
        self.looping
    }
    /// Map a game curve identifier to a pose slot.
    pub fn curve(&self, id: u32) -> Option<usize> {
        self.curves.iter().position(|(key, _)| *key == id)
    }
    /// Markers in playback order, before looping.
    pub fn markers(&self) -> &[AnimEvent] {
        &self.markers
    }
}
