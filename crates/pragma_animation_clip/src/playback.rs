use crate::{Clip, Extraction, Result, math::*};
use pragma_animation_core::{AnimationError::*, Delta, Local, Pose};

/// One occurrence on a named marker track.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AnimEvent {
    /// Clip-local time in seconds.
    pub time: f32,
    /// Game-defined track identifier.
    pub track: u32,
    /// Marker identifier within the track.
    pub id: u32,
}

/// Bounded buffer for one character. Samples append until the caller clears it.
#[derive(Debug)]
pub struct Events {
    items: Vec<AnimEvent>,
    limit: usize,
    dropped: usize,
}

impl Events {
    /// Allocate space for at most 4096 events.
    pub fn new(limit: usize) -> Result<Self> {
        if limit > 4096 {
            return Err(Limit("events"));
        }
        Ok(Self {
            items: Vec::with_capacity(limit),
            limit,
            dropped: 0,
        })
    }
    /// Start another frame.
    pub fn clear(&mut self) {
        self.items.clear();
        self.dropped = 0;
    }
    /// Events kept this frame.
    pub fn items(&self) -> &[AnimEvent] {
        &self.items
    }
    /// Count of later events that did not fit.
    pub fn dropped(&self) -> usize {
        self.dropped
    }
    fn append(&mut self, markers: &[AnimEvent], forward: bool) {
        let take = self
            .limit
            .saturating_sub(self.items.len())
            .min(markers.len());
        self.dropped = self
            .dropped
            .saturating_add(markers.len().saturating_sub(take));
        if forward {
            self.items.extend(markers.iter().take(take).copied());
        } else {
            self.items.extend(markers.iter().rev().take(take).copied());
        }
    }
}

#[derive(Clone, Copy)]
struct Time {
    cycle: i32,
    local: f32,
}

impl Clip {
    fn time(&self, t: f32) -> Result<Time> {
        if !t.is_finite() {
            return Err(Invalid("time"));
        }
        if !self.looping || self.length == 0. {
            return Ok(Time {
                cycle: 0,
                local: t.clamp(0., self.length),
            });
        }
        let cycle = scalar::floor(f64::from(t) / f64::from(self.length));
        if cycle.abs() > 1_000_000. {
            return Err(Limit("playback cycles"));
        }
        Ok(Time {
            cycle: cycle as i32,
            local: scalar::rem_euclid(t, self.length),
        })
    }

    /// Write the pose at `to`, with motion and events since `from`. Supply unwrapped
    /// times. Forward playback crosses (from, to], reverse playback [to, from).
    /// Discard scratch output on error. One call may cross at most 1024 cycles.
    pub fn sample(&self, from: f32, to: f32, out: &mut Pose, events: &mut Events) -> Result<()> {
        self.prepare(out)?;
        self.sample_into(from, to, out, Some(events))
    }

    /// Sample joint tracks, curves and motion after the update pass has gathered events.
    pub fn sample_pose(&self, from: f32, to: f32, out: &mut Pose) -> Result<()> {
        self.prepare(out)?;
        self.sample_into(from, to, out, None)
    }

    fn prepare(&self, out: &mut Pose) -> Result<()> {
        if !self.skeleton.same(out.skeleton()) || out.curves().len() != self.curves.len() {
            return Err(Layout);
        }
        out.reset()
    }

    fn sample_into(
        &self,
        from: f32,
        to: f32,
        out: &mut Pose,
        events: Option<&mut Events>,
    ) -> Result<()> {
        let a = self.time(from)?;
        let b = self.time(to)?;
        if a.cycle.abs_diff(b.cycle) > 1024 {
            return Err(Limit("sample interval"));
        }
        for (i, c) in &self.channels {
            let mut local = out.get(*i)?;
            c.apply(b.local, &mut local)?;
            out.set(*i, local)?;
        }
        for (i, (_, c)) in self.curves.iter().enumerate() {
            out.set_curve(i, c.sample(b.local)?.x)?;
        }
        if let Some(root) = self.root {
            self.extract(root, a, b, out)?;
        }
        if let Some(events) = events {
            self.collect(from, to, a, b, events)?;
        }
        Ok(())
    }

    /// Gather interval events in the update pass without evaluating joint tracks.
    pub fn events(&self, from: f32, to: f32, events: &mut Events) -> Result<()> {
        self.collect(from, to, self.time(from)?, self.time(to)?, events)
    }

    fn collect(&self, from: f32, to: f32, a: Time, b: Time, events: &mut Events) -> Result<()> {
        if a.cycle.abs_diff(b.cycle) > 1024 {
            return Err(Limit("sample interval"));
        }
        if !self.markers.is_empty() && from != to {
            let forward = from < to;
            // In reverse a seam belongs to the previous cycle. Its end and
            // the next cycle's zero must enter or leave the interval together.
            let reverse = |t: Time| {
                if self.looping && self.length > 0. && t.local == 0. {
                    Time {
                        cycle: t.cycle.saturating_sub(1),
                        local: self.length,
                    }
                } else {
                    t
                }
            };
            let (lo, hi) = if forward {
                (a, b)
            } else {
                (reverse(b), reverse(a))
            };
            for offset in 0..=lo.cycle.abs_diff(hi.cycle) {
                let cycle = if forward {
                    lo.cycle.saturating_add_unsigned(offset)
                } else {
                    hi.cycle.saturating_sub_unsigned(offset)
                };
                let split = |t| {
                    self.markers
                        .partition_point(|m| m.time < t || (forward && m.time == t))
                };
                let start = if cycle == lo.cycle {
                    split(lo.local)
                } else {
                    0
                };
                let end = if cycle == hi.cycle {
                    split(hi.local)
                } else {
                    self.markers.len()
                };
                events.append(self.markers.get(start..end).ok_or(Layout)?, forward);
            }
        }
        Ok(())
    }

    fn projected(&self, root: usize, t: f32) -> Result<Isometry3> {
        let Some(&Local::Trs(mut local)) = self.skeleton.rest().get(root) else {
            return Err(Layout);
        };
        for &index in &self.root_channels {
            self.channels
                .get(index)
                .ok_or(Layout)?
                .1
                .apply(t, &mut local)?;
        }
        Ok(Isometry3 {
            translation: local.translation,
            rotation: match self.extraction {
                Extraction::TranslationYaw(_) => Quat::from_rotation_y(local.rotation.to_euler().0),
                Extraction::Rigid(_) => local.rotation,
                _ => Quat::IDENTITY,
            },
        })
    }

    #[expect(
        clippy::arithmetic_side_effects,
        reason = "rigid composition with pragma_math"
    )]
    fn extract(&self, root: usize, a: Time, b: Time, out: &mut Pose) -> Result<()> {
        // X(t) takes the initial root to the sampled root. Keep the initial offset
        // in the pose. Across a seam insert the full cycle between the two phases.
        let origin = self.projected(root, 0.)?.inverse();
        let displacement = |t| self.projected(root, t).map(|p| p * origin);
        let start = displacement(a.local)?;
        let end = displacement(b.local)?;
        let mut delta = start.inverse();
        if a.cycle != b.cycle {
            let full = displacement(self.length)?;
            let step = if a.cycle < b.cycle {
                full
            } else {
                full.inverse()
            };
            for _ in 0..a.cycle.abs_diff(b.cycle) {
                delta = (delta * step).renormalize();
            }
        }
        out.set_motion((delta * end).renormalize())?;
        let local = out.get(root)?;
        let rest = end.inverse() * local.rigid_part();
        out.set(
            root,
            Transform {
                translation: rest.translation,
                rotation: rest.rotation,
                scale: local.scale,
            },
        )
    }
}

/// An in-place clip whose keys are stored relative to a reference pose.
#[derive(Clone, Debug)]
pub struct AdditiveClip {
    clip: Clip,
    rest: Delta,
}

impl Clip {
    /// Bake offsets for an in-place layer. For clips with extracted motion, sample
    /// the interval first and use [Delta::update] on the resulting displacement.
    pub fn into_additive(mut self, reference: &Pose) -> Result<AdditiveClip> {
        if self.root.is_some() {
            return Err(Invalid("extraction on additive clip"));
        }
        let rest = Delta::new(reference, &Pose::new(&self.skeleton, self.curves.len())?)?;
        for (joint, channel) in &mut self.channels {
            channel.make_relative(reference.get(*joint)?, 0.)?;
        }
        for ((_, channel), &value) in self.curves.iter_mut().zip(reference.curves()) {
            channel.make_relative(Transform::IDENTITY, value)?;
        }
        Ok(AdditiveClip { clip: self, rest })
    }
}

impl AdditiveClip {
    /// Sample offsets directly into reusable storage for [Pose::additive].
    pub fn sample(&self, from: f32, to: f32, out: &mut Delta, events: &mut Events) -> Result<()> {
        self.clip
            .sample_into(from, to, out.reset_from(&self.rest)?, Some(events))
    }

    /// Duration in seconds.
    pub fn length(&self) -> f32 {
        self.clip.length()
    }
}
