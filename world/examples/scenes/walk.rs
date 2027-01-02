//! Anything that can be put away, gone through down to its numbers. So what somebody gives a thing, a layer or a person
//! more of is there by itself.
use serde::ser::*;
use std::fmt::{Display, Error};

/// Who wants to know.
pub(super) trait Hears {
    /// Here is a field: whether to go into it.
    fn enters(&mut self, name: &'static str) -> bool;
    fn leaves(&mut self);
    /// `at`: which of a list it is, 0 if of none. What is no amount but a name, a count or a yes has `x` in thousandths.
    fn hears(&mut self, at: u64, bits: u64, x: f64);
}

pub(super) fn walk(it: &(impl Serialize + ?Sized), to: &mut impl Hears) {
    it.serialize(Walk { to, at: 0 }).expect("numbers");
}

/// One number for two.
pub(super) fn mix(a: u64, b: u64) -> u64 {
    let h = (a.rotate_left(23) ^ b).wrapping_mul(0x9e3779b185ebca87);
    (h ^ (h >> 32)).wrapping_mul(0xd6e8feb86659fd93)
}

struct Walk<'a, H> {
    to: &'a mut H,
    at: u64,
}

struct Each<'a, H> {
    to: &'a mut H,
    at: u64,
    k: u64,
}

/// Only what a key is called.
struct Key(u64);

impl Hears for Key {
    fn enters(&mut self, _: &'static str) -> bool {
        true
    }
    fn leaves(&mut self) {}
    fn hears(&mut self, at: u64, bits: u64, _: f64) {
        self.0 = mix(self.0, mix(at, bits));
    }
}

impl<H: Hears> Walk<'_, H> {
    fn name(self, n: u64) -> Result<(), Error> {
        self.to.hears(self.at, n, n as f64 * 1e-3);
        Ok(())
    }
}

impl<H: Hears> Each<'_, H> {
    fn next(&mut self, v: &(impl Serialize + ?Sized)) -> Result<(), Error> {
        self.k += 1;
        v.serialize(Walk { to: self.to, at: mix(self.at, self.k) })
    }

    fn field(&mut self, name: &'static str, v: &(impl Serialize + ?Sized)) -> Result<(), Error> {
        if self.to.enters(name) {
            v.serialize(Walk { to: self.to, at: self.at })?;
            self.to.leaves();
        }
        Ok(())
    }
}

macro_rules! names {
    ($($fn:ident $t:ty)*) => { $(fn $fn(self, v: $t) -> Result<(), Error> { self.name(v as u64) })* };
}

impl<'a, H: Hears> Serializer for Walk<'a, H> {
    type Ok = ();
    type Error = Error;
    type SerializeSeq = Each<'a, H>;
    type SerializeTuple = Each<'a, H>;
    type SerializeTupleStruct = Each<'a, H>;
    type SerializeTupleVariant = Each<'a, H>;
    type SerializeMap = Each<'a, H>;
    type SerializeStruct = Each<'a, H>;
    type SerializeStructVariant = Each<'a, H>;

    names! { serialize_bool bool serialize_i8 i8 serialize_i16 i16 serialize_i32 i32 serialize_i64 i64 }
    names! { serialize_u8 u8 serialize_u16 u16 serialize_u32 u32 serialize_u64 u64 serialize_char char }

    fn serialize_f32(self, v: f32) -> Result<(), Error> {
        self.to.hears(self.at, v.to_bits().into(), v.into());
        Ok(())
    }
    fn serialize_f64(self, v: f64) -> Result<(), Error> {
        self.to.hears(self.at, v.to_bits(), v);
        Ok(())
    }
    fn serialize_str(self, v: &str) -> Result<(), Error> {
        self.serialize_bytes(v.as_bytes())
    }
    fn serialize_bytes(self, v: &[u8]) -> Result<(), Error> {
        self.name(v.iter().fold(0, |h, &b| mix(h, b.into())) >> 40)
    }
    fn collect_str<T: Display + ?Sized>(self, v: &T) -> Result<(), Error> {
        self.serialize_str(&v.to_string())
    }
    fn serialize_none(self) -> Result<(), Error> {
        Ok(())
    }
    fn serialize_some<T: Serialize + ?Sized>(self, v: &T) -> Result<(), Error> {
        v.serialize(self)
    }
    fn serialize_unit(self) -> Result<(), Error> {
        Ok(())
    }
    fn serialize_unit_struct(self, _: &'static str) -> Result<(), Error> {
        Ok(())
    }
    fn serialize_unit_variant(self, _: &'static str, k: u32, _: &'static str) -> Result<(), Error> {
        self.name(k.into())
    }
    fn serialize_newtype_struct<T: Serialize + ?Sized>(self, _: &'static str, v: &T) -> Result<(), Error> {
        v.serialize(self)
    }
    fn serialize_newtype_variant<T: Serialize + ?Sized>(self, _: &'static str, k: u32, _: &'static str, v: &T) -> Result<(), Error> {
        v.serialize(self.of(k))
    }
    fn serialize_seq(self, _: Option<usize>) -> Result<Each<'a, H>, Error> {
        Ok(self.each())
    }
    fn serialize_tuple(self, _: usize) -> Result<Each<'a, H>, Error> {
        Ok(self.each())
    }
    fn serialize_tuple_struct(self, _: &'static str, _: usize) -> Result<Each<'a, H>, Error> {
        Ok(self.each())
    }
    fn serialize_tuple_variant(self, _: &'static str, k: u32, _: &'static str, _: usize) -> Result<Each<'a, H>, Error> {
        Ok(self.of(k).each())
    }
    fn serialize_map(self, _: Option<usize>) -> Result<Each<'a, H>, Error> {
        Ok(self.each())
    }
    fn serialize_struct(self, _: &'static str, _: usize) -> Result<Each<'a, H>, Error> {
        Ok(self.each())
    }
    fn serialize_struct_variant(self, _: &'static str, k: u32, _: &'static str, _: usize) -> Result<Each<'a, H>, Error> {
        Ok(self.of(k).each())
    }
}

impl<'a, H: Hears> Walk<'a, H> {
    fn each(self) -> Each<'a, H> {
        Each { to: self.to, at: self.at, k: 0 }
    }

    /// The `k`th of several things it can be.
    fn of(self, k: u32) -> Self {
        self.to.hears(self.at, k.into(), f64::from(k) * 1e-3);
        self
    }
}

macro_rules! lists {
    ($($t:ident $fn:ident)*) => { $(impl<H: Hears> $t for Each<'_, H> {
        type Ok = ();
        type Error = Error;
        fn $fn<T: Serialize + ?Sized>(&mut self, v: &T) -> Result<(), Error> { self.next(v) }
        fn end(self) -> Result<(), Error> { Ok(()) }
    })* };
}
lists! { SerializeSeq serialize_element SerializeTuple serialize_element SerializeTupleStruct serialize_field SerializeTupleVariant serialize_field }

macro_rules! fields {
    ($($t:ident)*) => { $(impl<H: Hears> $t for Each<'_, H> {
        type Ok = ();
        type Error = Error;
        fn serialize_field<T: Serialize + ?Sized>(&mut self, name: &'static str, v: &T) -> Result<(), Error> { self.field(name, v) }
        fn end(self) -> Result<(), Error> { Ok(()) }
    })* };
}
fields! { SerializeStruct SerializeStructVariant }

/// In whatever order it comes, each goes by its key.
impl<H: Hears> SerializeMap for Each<'_, H> {
    type Ok = ();
    type Error = Error;
    fn serialize_key<T: Serialize + ?Sized>(&mut self, key: &T) -> Result<(), Error> {
        let mut it = Key(0);
        walk(key, &mut it);
        self.k = it.0;
        Ok(())
    }
    fn serialize_value<T: Serialize + ?Sized>(&mut self, v: &T) -> Result<(), Error> {
        v.serialize(Walk { to: self.to, at: mix(self.at, self.k) })
    }
    fn end(self) -> Result<(), Error> {
        Ok(())
    }
}
