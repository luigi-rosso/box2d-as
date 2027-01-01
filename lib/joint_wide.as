// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-License-Identifier: MIT
// Revolute joints four at a time, bit for bit the scalar kernels in lib/revolute_joint.as. T is v128,
// generic only so a build without SIMD never compiles it.

import { B2_NULL_INDEX, FLT_MAX } from "./core";
import { b2BodySim, b2BodyState, b2GetBodySimAddress, b2StateAddress, b2_dynamicFlag } from "./body";
import { B2_PI, b2UnwindAngle } from "./math_functions";
import { b2JointSim, b2JointSimAt, b2RevoluteJoint } from "./joint";
import { b2_revoluteJoint } from "./types";
import { b2AddL, b2ColumnsL, b2CrossL, b2DivL, b2DotL, b2FloatW, b2MulAddL, b2MulL, b2MulSubL, b2NegL, b2SetL, b2SetLoadL, b2SubL, b2TransposeL } from "./simd";
import { b2StepContext } from "./solver";
import { b2_awakeSet } from "./solver_set";

// Four consecutive joint sims of one color
export struct b2RevoluteJointWide {
	// Off when the scalar kernels solve these joints
	active: bool = false;
	sims: usize = 0;
	statesA: FixedArray<usize, 4>;
	statesB: FixedArray<usize, 4>;
	// The body sims, for the prepare
	simsA: FixedArray<usize, 4>;
	simsB: FixedArray<usize, 4>;
	slots: FixedArray<b2FloatW, 47>;
}

const SLOTS = offsetof<b2RevoluteJointWide>("slots");

const INVMASSA = SLOTS + 16 * 0;
const INVMASSB = SLOTS + 16 * 1;
const INVIA = SLOTS + 16 * 2;
const INVIB = SLOTS + 16 * 3;
const FRAMEA = SLOTS + 16 * 4;
const FRAMEB = SLOTS + 16 * 8;
const DELTACENTERX = SLOTS + 16 * 12;
const DELTACENTERY = SLOTS + 16 * 13;
const BIASRATE = SLOTS + 16 * 14;
const MASSSCALE = SLOTS + 16 * 15;
const IMPULSESCALE = SLOTS + 16 * 16;
const LINEARIMPULSEX = SLOTS + 16 * 17;
const LINEARIMPULSEY = SLOTS + 16 * 18;
const SPRINGIMPULSE = SLOTS + 16 * 19;
const MOTORIMPULSE = SLOTS + 16 * 20;
const LOWERIMPULSE = SLOTS + 16 * 21;
const UPPERIMPULSE = SLOTS + 16 * 22;

// Lane masks, off where neither body can turn
const SPRING = SLOTS + 16 * 23;
const MOTOR = SLOTS + 16 * 24;
const LIMIT = SLOTS + 16 * 25;

const AXIALMASS = SLOTS + 16 * 26;
const SPRINGBIASRATE = SLOTS + 16 * 27;
const SPRINGMASSSCALE = SLOTS + 16 * 28;
const SPRINGIMPULSESCALE = SLOTS + 16 * 29;
const TARGETANGLE = SLOTS + 16 * 30;
const MOTORSPEED = SLOTS + 16 * 31;
const MAXMOTORIMPULSE = SLOTS + 16 * 32;
const LOWERANGLE = SLOTS + 16 * 33;
const UPPERANGLE = SLOTS + 16 * 34;

// Fixed until the next position update, so relax leaves them for the warm start and solve after it
const RAX = SLOTS + 16 * 35;
const RAY = SLOTS + 16 * 36;
const RBX = SLOTS + 16 * 37;
const RBY = SLOTS + 16 * 38;
const SEPARATIONX = SLOTS + 16 * 39;
const SEPARATIONY = SLOTS + 16 * 40;
const K11 = SLOTS + 16 * 41;
const K12 = SLOTS + 16 * 42;
const K22 = SLOTS + 16 * 43;
const INVDET = SLOTS + 16 * 44;
const JOINTANGLE = SLOTS + 16 * 45;
const SPRINGANGLE = SLOTS + 16 * 46;

const SIM_SIZE = sizeof<b2JointSim>();
const SIM_MASS = offsetof<b2JointSim>("invMassA");
const SIM_FRAMEA = offsetof<b2JointSim>("localFrameA");
const SIM_FRAMEB = offsetof<b2JointSim>("localFrameB");
const SIM_TUNING = offsetof<b2JointSim>("constraintHertz");
const SIM_SOFTNESS = offsetof<b2JointSim>("constraintSoftness");
const REVOLUTE = offsetof<b2JointSim>("payload");
const RJ_IMPULSES = REVOLUTE + offsetof<b2RevoluteJoint>("linearImpulse");
const RJ_LIMITIMPULSES = REVOLUTE + offsetof<b2RevoluteJoint>("lowerImpulse");
const RJ_TARGET = REVOLUTE + offsetof<b2RevoluteJoint>("targetAngle");
const RJ_UPPERANGLE = REVOLUTE + offsetof<b2RevoluteJoint>("upperAngle");
const RJ_ENABLE = REVOLUTE + offsetof<b2RevoluteJoint>("enableSpring");

const BODY_TRANSFORM = offsetof<b2BodySim>("transform");
const BODY_CENTER = offsetof<b2BodySim>("center");
const BODY_LOCALCENTER = offsetof<b2BodySim>("localCenter");
const BODY_MASS = offsetof<b2BodySim>("invMass");

const BS_VELOCITY = offsetof<b2BodyState>("linearVelocity");
const BS_DELTA = offsetof<b2BodyState>("deltaPosition");

@inline function select<T>(mask: T, a: T, b: T): T {
	return v128.bitselect(a, b, mask);
}

// One 16 byte row of the four sims, as lanes
@inline function gatherSims<T>(sims: usize, offset: usize): b2ColumnsL<T> {
	let p = sims + offset;
	return b2TransposeL<v128>(v128.load(p), v128.load(p + SIM_SIZE), v128.load(p + 2 * SIM_SIZE), v128.load(p + 3 * SIM_SIZE));
}

@inline function scatterSims<T>(sims: usize, offset: usize, x: T, y: T, z: T, w: T): void {
	let rows = b2TransposeL<T>(x, y, z, w);
	let p = sims + offset;
	v128.store(p, rows.c0);
	v128.store(p + SIM_SIZE, rows.c1);
	v128.store(p + 2 * SIM_SIZE, rows.c2);
	v128.store(p + 3 * SIM_SIZE, rows.c3);
}

// One 16 byte row at each of the four addresses listed at p, as lanes
@inline function gatherAt<T>(p: usize, offset: usize): b2ColumnsL<T> {
	return b2TransposeL<v128>(
		v128.load(load<usize>(p) + offset),
		v128.load(load<usize>(p + 4) + offset),
		v128.load(load<usize>(p + 8) + offset),
		v128.load(load<usize>(p + 12) + offset)
	);
}

@inline function storeVelocity<T>(state: usize, flags: i32, row: T): void {
	if ((flags & b2_dynamicFlag) != 0) {
		v128.store(state + BS_VELOCITY, row);
	}
}

@inline function scatterVelocities<T>(p: usize, vX: T, vY: T, w: T, flags: T): void {
	let rows = b2TransposeL<v128>(vX, vY, w, flags);
	storeVelocity(load<usize>(p), i32x4.extract_lane(flags, 0), rows.c0);
	storeVelocity(load<usize>(p + 4), i32x4.extract_lane(flags, 1), rows.c1);
	storeVelocity(load<usize>(p + 8), i32x4.extract_lane(flags, 2), rows.c2);
	storeVelocity(load<usize>(p + 12), i32x4.extract_lane(flags, 3), rows.c3);
}

@inline function storeColumns<T>(p: usize, c: b2ColumnsL<T>): void {
	v128.store(p, c.c0);
	v128.store(p + 16, c.c1);
	v128.store(p + 32, c.c2);
	v128.store(p + 48, c.c3);
}

// b2Atan2
@inline function atan2<T>(y: T, x: T): T {
	let zero = f32x4.splat(0.0);
	let ax = f32x4.abs(x);
	let ay = f32x4.abs(y);
	let steep = f32x4.gt(ay, ax);
	let a = b2DivL(select(f32x4.lt(ay, ax), ay, ax), select(steep, ay, ax));

	let s = b2MulL(a, a);
	let c = b2MulL(s, a);
	let q = b2MulL(s, s);
	let r = b2MulAddL(f32x4.splat(0.18681418), f32x4.splat(0.024840285), q);
	let t = b2SubL(b2MulL(f32x4.splat(-0.094097948), q), f32x4.splat(0.33213072));
	r = b2AddL(b2MulL(r, s), t);
	r = b2AddL(b2MulL(r, c), a);

	r = select(steep, b2SubL(f32x4.splat(1.57079637), r), r);
	r = select(f32x4.lt(x, zero), b2SubL(f32x4.splat(3.14159274), r), r);
	r = select(f32x4.lt(y, zero), b2NegL(r), r);
	return v128.andnot(r, v128.and(f32x4.eq(x, zero), f32x4.eq(y, zero)));
}

// rasc has no f64x2, and b2UnwindAngle works in doubles
@inline function unwindAngle<T>(a: T): T {
	return b2SetL<v128>(
		b2UnwindAngle(f32x4.extract_lane(a, 0)),
		b2UnwindAngle(f32x4.extract_lane(a, 1)),
		b2UnwindAngle(f32x4.extract_lane(a, 2)),
		b2UnwindAngle(f32x4.extract_lane(a, 3))
	);
}

function updateGeometry(wide: usize): void {
	let dA = gatherAt<v128>(wide + offsetof<b2RevoluteJointWide>("statesA"), BS_DELTA);
	let dB = gatherAt<v128>(wide + offsetof<b2RevoluteJointWide>("statesB"), BS_DELTA);

	// b2RotateVector
	let frameAX = v128.load(wide + FRAMEA);
	let frameAY = v128.load(wide + FRAMEA + 16);
	let frameBX = v128.load(wide + FRAMEB);
	let frameBY = v128.load(wide + FRAMEB + 16);
	let rAX = b2CrossL(dA.c2, dA.c3, frameAY, frameAX);
	let rAY = b2DotL(dA.c3, dA.c2, frameAX, frameAY);
	let rBX = b2CrossL(dB.c2, dB.c3, frameBY, frameBX);
	let rBY = b2DotL(dB.c3, dB.c2, frameBX, frameBY);
	v128.store(wide + RAX, rAX);
	v128.store(wide + RAY, rAY);
	v128.store(wide + RBX, rBX);
	v128.store(wide + RBY, rBY);

	let separationX = b2AddL(b2SubL(dB.c0, dA.c0), b2SubL(rBX, rAX));
	let separationY = b2AddL(b2SubL(dB.c1, dA.c1), b2SubL(rBY, rAY));
	v128.store(wide + SEPARATIONX, b2AddL(separationX, v128.load(wide + DELTACENTERX)));
	v128.store(wide + SEPARATIONY, b2AddL(separationY, v128.load(wide + DELTACENTERY)));

	let invIA = v128.load(wide + INVIA);
	let invIB = v128.load(wide + INVIB);
	let mass = b2AddL(v128.load(wide + INVMASSA), v128.load(wide + INVMASSB));
	let k11 = b2MulAddL(b2MulAddL(mass, b2MulL(rAY, rAY), invIA), b2MulL(rBY, rBY), invIB);
	let k12 = b2MulSubL(b2MulL(b2MulL(b2NegL(rAY), rAX), invIA), b2MulL(rBY, rBX), invIB);
	let k22 = b2MulAddL(b2MulAddL(mass, b2MulL(rAX, rAX), invIA), b2MulL(rBX, rBX), invIB);
	let det = b2CrossL(k11, k12, k12, k22);
	v128.store(wide + K11, k11);
	v128.store(wide + K12, k12);
	v128.store(wide + K22, k22);
	v128.store(wide + INVDET, select(f32x4.ne(det, f32x4.splat(0.0)), b2DivL(f32x4.splat(1.0), det), det));

	let spring = v128.load(wide + SPRING);
	if (v128.any_true(v128.or(spring, v128.load(wide + LIMIT)))) {
		// b2InvMulRot of the two b2MulRot
		let frameAC = v128.load(wide + FRAMEA + 32);
		let frameAS = v128.load(wide + FRAMEA + 48);
		let frameBC = v128.load(wide + FRAMEB + 32);
		let frameBS = v128.load(wide + FRAMEB + 48);
		let qAS = b2DotL(dA.c3, dA.c2, frameAC, frameAS);
		let qAC = b2CrossL(dA.c2, dA.c3, frameAS, frameAC);
		let qBS = b2DotL(dB.c3, dB.c2, frameBC, frameBS);
		let qBC = b2CrossL(dB.c2, dB.c3, frameBS, frameBC);
		let angle = atan2(b2CrossL(qAC, qAS, qBC, qBS), b2DotL(qAC, qAS, qBC, qBS));
		v128.store(wide + JOINTANGLE, angle);
		if (v128.any_true(spring)) {
			v128.store(wide + SPRINGANGLE, unwindAngle(b2SubL(angle, v128.load(wide + TARGETANGLE))));
		}
	}
}

// b2MakeSoft
@inline function makeSoft<T>(hertz: T, zeta: T, h: T): b2ColumnsL<T> {
	let one = f32x4.splat(1.0);
	let two = f32x4.splat(2.0);
	let omega = b2MulL(f32x4.splat(2.0 * B2_PI), hertz);
	let a1 = b2MulAddL(b2MulL(two, zeta), h, omega);
	let a2 = b2MulL(b2MulL(h, omega), a1);
	let a3 = b2DivL(one, b2AddL(one, a2));
	let on = f32x4.ne(hertz, f32x4.splat(0.0));
	let soft: b2ColumnsL<T>;
	soft.c0 = v128.and(b2DivL(omega, a1), on);
	soft.c1 = v128.and(b2MulL(a2, a3), on);
	soft.c2 = v128.and(a3, on);
	soft.c3 = on;
	return soft;
}

// The frame at an address relative to its bodies' centers, in world rotation
@inline function prepareFrame<T>(frame: usize, bodies: usize, local: b2ColumnsL<T>): void {
	let pose = gatherAt<T>(bodies, BODY_TRANSFORM);
	let center = gatherAt<T>(bodies, BODY_LOCALCENTER);
	let c = pose.c2;
	let s = pose.c3;
	let x = b2SubL(local.c0, center.c0);
	let y = b2SubL(local.c1, center.c1);
	v128.store(frame, b2CrossL(c, s, y, x));
	v128.store(frame + 16, b2DotL(s, c, x, y));
	v128.store(frame + 32, b2CrossL(c, s, local.c3, local.c2));
	v128.store(frame + 48, b2DotL(s, c, local.c2, local.c3));
}

// Lists the body sim and state of each joint, or answers false to leave the joints to the scalar kernels
function findBodies(wide: ref b2RevoluteJointWide, sims: usize, context: b2StepContext): bool {
	let world = context.world;
	for (let i = 0; i < 4; ++i) {
		let baseView = b2JointSimAt(sims + <usize>i * SIM_SIZE);
		ref base = unchecked(baseView[0]);
		// The scalar solve checks the thresholds
		if (base.type != b2_revoluteJoint || base.forceThreshold < FLT_MAX || base.torqueThreshold < FLT_MAX) {
			return false;
		}
		let idA = base.bodyIdA;
		let idB = base.bodyIdB;
		wide.simsA[i] = b2GetBodySimAddress(world, idA);
		wide.simsB[i] = b2GetBodySimAddress(world, idB);
		wide.statesA[i] = b2StateAddress(context.states, world.bodies[idA].setIndex == b2_awakeSet ? world.bodies[idA].localIndex : B2_NULL_INDEX);
		wide.statesB[i] = b2StateAddress(context.states, world.bodies[idB].setIndex == b2_awakeSet ? world.bodies[idB].localIndex : B2_NULL_INDEX);
	}
	return true;
}

// b2PrepareJoint for the four sims at an address. Answers false when the scalar kernels have to solve them.
export function b2PrepareRevoluteJointsWide(wide: ref b2RevoluteJointWide, address: usize, sims: usize, context: b2StepContext): bool {
	wide.active = findBodies(wide, sims, context);
	if (wide.active == false) {
		return false;
	}
	wide.sims = sims;
	let simsA = address + offsetof<b2RevoluteJointWide>("simsA");
	let simsB = address + offsetof<b2RevoluteJointWide>("simsB");

	let massA = gatherAt<v128>(simsA, BODY_MASS);
	let massB = gatherAt<v128>(simsB, BODY_MASS);
	let k = b2AddL(massA.c1, massB.c1);
	v128.store(address + INVMASSA, massA.c0);
	v128.store(address + INVMASSB, massB.c0);
	v128.store(address + INVIA, massA.c1);
	v128.store(address + INVIB, massB.c1);
	v128.store(address + AXIALMASS, v128.and(b2DivL(f32x4.splat(1.0), k), f32x4.gt(k, f32x4.splat(0.0))));
	scatterSims<v128>(sims, SIM_MASS, massA.c0, massB.c0, massA.c1, massB.c1);

	prepareFrame(address + FRAMEA, simsA, gatherSims<v128>(sims, SIM_FRAMEA));
	prepareFrame(address + FRAMEB, simsB, gatherSims<v128>(sims, SIM_FRAMEB));
	let centerA = gatherAt<v128>(simsA, BODY_CENTER);
	let centerB = gatherAt<v128>(simsB, BODY_CENTER);
	v128.store(address + DELTACENTERX, b2SubL(centerB.c0, centerA.c0));
	v128.store(address + DELTACENTERY, b2SubL(centerB.c1, centerA.c1));

	// Clamp joint hertz based on the time step to reduce jitter.
	let h = f32x4.splat(context.h);
	let tuning = gatherSims<v128>(sims, SIM_TUNING);
	let maxHertz = f32x4.splat(0.25 * context.inv_h);
	let soft = makeSoft(select(f32x4.lt(tuning.c0, maxHertz), tuning.c0, maxHertz), tuning.c1, h);
	v128.store(address + BIASRATE, soft.c0);
	v128.store(address + MASSSCALE, soft.c1);
	v128.store(address + IMPULSESCALE, soft.c2);
	scatterSims<v128>(sims, SIM_SOFTNESS, soft.c0, soft.c1, soft.c2, gatherSims<v128>(sims, SIM_SOFTNESS).c3);

	// The last two lanes are the spring's hertz and damping ratio
	let limits = gatherSims<v128>(sims, RJ_LIMITIMPULSES);
	if (context.enableWarmStarting) {
		storeColumns(address + LINEARIMPULSEX, gatherSims<v128>(sims, RJ_IMPULSES));
		v128.store(address + LOWERIMPULSE, limits.c0);
		v128.store(address + UPPERIMPULSE, limits.c1);
	} else {
		memory.fill(address + LINEARIMPULSEX, 0, UPPERIMPULSE + 16 - LINEARIMPULSEX);
	}

	let target = gatherSims<v128>(sims, RJ_TARGET);
	v128.store(address + TARGETANGLE, target.c0);
	v128.store(address + MAXMOTORIMPULSE, b2MulL(h, target.c1));
	v128.store(address + MOTORSPEED, target.c2);
	v128.store(address + LOWERANGLE, target.c3);
	v128.store(address + UPPERANGLE, gatherSims<v128>(sims, RJ_UPPERANGLE).c0);

	// The three bools are the bytes from here
	let enable = b2SetLoadL<v128>(sims + RJ_ENABLE, sims + SIM_SIZE + RJ_ENABLE, sims + 2 * SIM_SIZE + RJ_ENABLE, sims + 3 * SIM_SIZE + RJ_ENABLE);
	let turns = f32x4.ne(k, f32x4.splat(0.0));
	let none = i32x4.splat(0);
	let spring = v128.and(turns, i32x4.ne(v128.and(enable, i32x4.splat(0xff)), none));
	v128.store(address + SPRING, spring);
	v128.store(address + MOTOR, v128.and(turns, i32x4.ne(v128.and(enable, i32x4.splat(0xff00)), none)));
	v128.store(address + LIMIT, v128.and(turns, i32x4.ne(v128.and(enable, i32x4.splat(0xff0000)), none)));
	if (v128.any_true(spring)) {
		let springSoft = makeSoft(limits.c2, limits.c3, h);
		v128.store(address + SPRINGBIASRATE, springSoft.c0);
		v128.store(address + SPRINGMASSSCALE, springSoft.c1);
		v128.store(address + SPRINGIMPULSESCALE, springSoft.c2);
	}

	updateGeometry(address);
	return true;
}

// Applies an impulse, with the turning impulse besides what it has at the anchors
@inline function applyImpulse<T>(
	wide: usize,
	a: b2ColumnsL<T>,
	b: b2ColumnsL<T>,
	impulseX: T,
	impulseY: T,
	axialImpulse: T
): void {
	let mA = v128.load(wide + INVMASSA);
	let mB = v128.load(wide + INVMASSB);
	let turnA = b2AddL(b2CrossL(v128.load(wide + RAX), v128.load(wide + RAY), impulseX, impulseY), axialImpulse);
	let turnB = b2AddL(b2CrossL(v128.load(wide + RBX), v128.load(wide + RBY), impulseX, impulseY), axialImpulse);
	scatterVelocities(
		wide + offsetof<b2RevoluteJointWide>("statesA"),
		b2MulSubL(a.c0, mA, impulseX),
		b2MulSubL(a.c1, mA, impulseY),
		b2MulSubL(a.c2, v128.load(wide + INVIA), turnA),
		a.c3
	);
	scatterVelocities(
		wide + offsetof<b2RevoluteJointWide>("statesB"),
		b2MulAddL(b.c0, mB, impulseX),
		b2MulAddL(b.c1, mB, impulseY),
		b2MulAddL(b.c2, v128.load(wide + INVIB), turnB),
		b.c3
	);
}

export function b2WarmStartRevoluteJointsWide(wide: usize): void {
	let axialImpulse = b2AddL(v128.load(wide + SPRINGIMPULSE), v128.load(wide + MOTORIMPULSE));
	axialImpulse = b2SubL(b2AddL(axialImpulse, v128.load(wide + LOWERIMPULSE)), v128.load(wide + UPPERIMPULSE));
	applyImpulse(
		wide,
		gatherAt<v128>(wide + offsetof<b2RevoluteJointWide>("statesA"), BS_VELOCITY),
		gatherAt<v128>(wide + offsetof<b2RevoluteJointWide>("statesB"), BS_VELOCITY),
		v128.load(wide + LINEARIMPULSEX),
		v128.load(wide + LINEARIMPULSEY),
		axialImpulse
	);
}

// The impulse of one limit at distance C, its sum kept at p in the limited lanes
@inline function solveLimit<T>(wide: usize, p: usize, C: T, Cdot: T, invH: f32, useBias: bool): T {
	let zero = f32x4.splat(0.0);
	let apart = f32x4.gt(C, zero);
	let bias = b2MulL(C, f32x4.splat(invH));
	let massScale = f32x4.splat(1.0);
	let impulseScale = zero;
	if (useBias) {
		bias = select(apart, bias, b2MulL(v128.load(wide + BIASRATE), C));
		massScale = select(apart, massScale, v128.load(wide + MASSSCALE));
		impulseScale = select(apart, zero, v128.load(wide + IMPULSESCALE));
	} else {
		bias = v128.and(bias, apart);
	}

	let oldImpulse = v128.load(p);
	let impulse = b2MulL(b2MulL(b2NegL(massScale), v128.load(wide + AXIALMASS)), b2AddL(Cdot, bias));
	impulse = b2MulSubL(impulse, impulseScale, oldImpulse);
	let lowest = b2NegL(oldImpulse);
	impulse = select(f32x4.gt(impulse, lowest), impulse, lowest);
	v128.store(p, select(v128.load(wide + LIMIT), b2AddL(oldImpulse, impulse), oldImpulse));
	return impulse;
}

export function b2SolveRevoluteJointsWide(wide: usize, invH: f32, useBias: bool): void {
	if (useBias == false) {
		updateGeometry(wide);
	}

	let a = gatherAt<v128>(wide + offsetof<b2RevoluteJointWide>("statesA"), BS_VELOCITY);
	let b = gatherAt<v128>(wide + offsetof<b2RevoluteJointWide>("statesB"), BS_VELOCITY);
	let invIA = v128.load(wide + INVIA);
	let invIB = v128.load(wide + INVIB);
	let axialMass = v128.load(wide + AXIALMASS);
	let k = b2AddL(invIA, invIB);
	let angularCdot = b2SubL(b.c2, a.c2);
	let axialImpulse = f32x4.splat(0.0);

	let spring = v128.load(wide + SPRING);
	if (v128.any_true(spring)) {
		let bias = b2MulL(v128.load(wide + SPRINGBIASRATE), v128.load(wide + SPRINGANGLE));
		let oldImpulse = v128.load(wide + SPRINGIMPULSE);
		let impulse = b2MulL(b2MulL(b2NegL(v128.load(wide + SPRINGMASSSCALE)), axialMass), b2AddL(angularCdot, bias));
		impulse = b2MulSubL(impulse, v128.load(wide + SPRINGIMPULSESCALE), oldImpulse);
		v128.store(wide + SPRINGIMPULSE, select(spring, b2AddL(oldImpulse, impulse), oldImpulse));

		angularCdot = select(spring, b2MulAddL(angularCdot, k, impulse), angularCdot);
		axialImpulse = select(spring, b2AddL(axialImpulse, impulse), axialImpulse);
	}

	let motor = v128.load(wide + MOTOR);
	if (v128.any_true(motor)) {
		let Cdot = b2SubL(angularCdot, v128.load(wide + MOTORSPEED));
		let oldImpulse = v128.load(wide + MOTORIMPULSE);
		let maxImpulse = v128.load(wide + MAXMOTORIMPULSE);
		let lower = b2SubL(b2NegL(maxImpulse), oldImpulse);
		let upper = b2SubL(maxImpulse, oldImpulse);
		let impulse = b2MulL(b2NegL(axialMass), Cdot);
		impulse = select(f32x4.lt(impulse, lower), lower, select(f32x4.gt(impulse, upper), upper, impulse));
		v128.store(wide + MOTORIMPULSE, select(motor, b2AddL(oldImpulse, impulse), oldImpulse));

		angularCdot = select(motor, b2MulAddL(angularCdot, k, impulse), angularCdot);
		axialImpulse = select(motor, b2AddL(axialImpulse, impulse), axialImpulse);
	}

	let limit = v128.load(wide + LIMIT);
	if (v128.any_true(limit)) {
		let jointAngle = v128.load(wide + JOINTANGLE);
		let lowerC = b2SubL(jointAngle, v128.load(wide + LOWERANGLE));
		let impulse = solveLimit(wide, wide + LOWERIMPULSE, lowerC, angularCdot, invH, useBias);
		angularCdot = select(limit, b2MulAddL(angularCdot, k, impulse), angularCdot);
		axialImpulse = select(limit, b2AddL(axialImpulse, impulse), axialImpulse);

		// The upper limit flips the signs
		let upperC = b2SubL(v128.load(wide + UPPERANGLE), jointAngle);
		impulse = solveLimit(wide, wide + UPPERIMPULSE, upperC, b2NegL(angularCdot), invH, useBias);
		axialImpulse = select(limit, b2SubL(axialImpulse, impulse), axialImpulse);
	}

	// Solve point-to-point constraint
	let rAX = v128.load(wide + RAX);
	let rAY = v128.load(wide + RAY);
	let rBX = v128.load(wide + RBX);
	let rBY = v128.load(wide + RBY);
	let CdotX = b2SubL(b2MulAddL(b.c0, b2NegL(b.c2), rBY), b2MulAddL(a.c0, b2NegL(a.c2), rAY));
	let CdotY = b2SubL(b2MulAddL(b.c1, b.c2, rBX), b2MulAddL(a.c1, a.c2, rAX));
	CdotX = b2MulAddL(CdotX, axialImpulse, b2DotL(b2NegL(invIA), b2NegL(invIB), rAY, rBY));
	CdotY = b2MulAddL(CdotY, axialImpulse, b2DotL(invIA, invIB, rAX, rBX));

	let biasX = f32x4.splat(0.0);
	let biasY = f32x4.splat(0.0);
	let massScale = f32x4.splat(1.0);
	let impulseScale = f32x4.splat(0.0);
	if (useBias) {
		let biasRate = v128.load(wide + BIASRATE);
		biasX = b2MulL(biasRate, v128.load(wide + SEPARATIONX));
		biasY = b2MulL(biasRate, v128.load(wide + SEPARATIONY));
		massScale = v128.load(wide + MASSSCALE);
		impulseScale = v128.load(wide + IMPULSESCALE);
	}

	// b2Solve22
	let rhsX = b2AddL(CdotX, biasX);
	let rhsY = b2AddL(CdotY, biasY);
	let k12 = v128.load(wide + K12);
	let invDet = v128.load(wide + INVDET);
	let x = b2MulL(invDet, b2CrossL(v128.load(wide + K22), k12, rhsY, rhsX));
	let y = b2MulL(invDet, b2CrossL(v128.load(wide + K11), k12, rhsX, rhsY));

	let oldX = v128.load(wide + LINEARIMPULSEX);
	let oldY = v128.load(wide + LINEARIMPULSEY);
	let impulseX = b2MulSubL(b2MulL(b2NegL(massScale), x), impulseScale, oldX);
	let impulseY = b2MulSubL(b2MulL(b2NegL(massScale), y), impulseScale, oldY);
	v128.store(wide + LINEARIMPULSEX, b2AddL(oldX, impulseX));
	v128.store(wide + LINEARIMPULSEY, b2AddL(oldY, impulseY));

	applyImpulse(wide, a, b, impulseX, impulseY, axialImpulse);
}

// Puts the impulses back in the sims
export function b2StoreRevoluteJointsWide(joints: StaticArray<b2RevoluteJointWide>, count: i32): void {
	for (let i = 0; i < count; ++i) {
		if (joints[i].active == false) {
			continue;
		}
		let wide = changetype<usize>(joints) + <usize>i * sizeof<b2RevoluteJointWide>();
		scatterSims<v128>(
			joints[i].sims,
			RJ_IMPULSES,
			v128.load(wide + LINEARIMPULSEX),
			v128.load(wide + LINEARIMPULSEY),
			v128.load(wide + SPRINGIMPULSE),
			v128.load(wide + MOTORIMPULSE)
		);

		let lower = wide + LOWERIMPULSE;
		let upper = wide + UPPERIMPULSE;
		for (let j = 0; j < 4; ++j) {
			let limits = joints[i].sims + <usize>j * SIM_SIZE + RJ_LIMITIMPULSES;
			store<f32>(limits, load<f32>(lower + 4 * <usize>j));
			store<f32>(limits + 4, load<f32>(upper + 4 * <usize>j));
		}
	}
}
