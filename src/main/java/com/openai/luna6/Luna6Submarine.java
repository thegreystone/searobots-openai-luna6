package com.openai.luna6;

import se.hirt.searobots.api.BattleArea;
import se.hirt.searobots.api.ContactEstimate;
import se.hirt.searobots.api.FiringSolution;
import se.hirt.searobots.api.MatchContext;
import se.hirt.searobots.api.MatchResult;
import se.hirt.searobots.api.Pose;
import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.SonarTrack;
import se.hirt.searobots.api.SubmarineController;
import se.hirt.searobots.api.SubmarineInput;
import se.hirt.searobots.api.SubmarineOutput;
import se.hirt.searobots.api.SubmarineState;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.TorpedoController;
import se.hirt.searobots.api.TorpedoLaunchCommand;
import se.hirt.searobots.api.Vec3;

import java.util.List;
import java.util.Locale;

/** Autonomous search, evasion, and attack controller for the Luna 6 submarine. */
public final class Luna6Submarine implements SubmarineController {
	private static final double CRUISE_DEPTH = -190.0;
	private static final double EVASION_DEPTH = -270.0;
	private static final double SURFACE_LIMIT = -24.0;
	private static final double FLOOR_CLEARANCE = 100.0;
	private static final double CONTACT_MAX_AGE = 24.0;
	private static final double MIN_NAV_SOLUTION_QUALITY = 0.15;
	private static final double TORPEDO_ALERT_RANGE = 5_500.0;
	private static final double ATTACK_RANGE = 4_000.0;
	private static final double MIN_COMFORT_RANGE = 1_650.0;
	private static final double TORPEDO_SPEED_ESTIMATE = 21.5;
	private static final double FUSE_RADIUS = 24.0;
	private static final long PING_PERIOD = 250;
	private static final long SHOT_INTERVAL = 120;
	private static final int MAX_SHOTS_PER_PING = 2;
	private static final int[] TERRAIN_SAMPLES = {400, 1_000, 1_800};
	private static final int[] DEPTH_SAMPLES = {300, 700};
	private static final double[] SALVO_LANES = {-30.0, 30.0, -20.0, 20.0, -10.0, 10.0, 0.0, 0.0};

	private TerrainMap terrain;
	private BattleArea battleArea;
	private SonarTrack track;
	private double targetDepth = CRUISE_DEPTH;
	private double lastTargetHeading;
	private double lastTargetSpeed;
	private double patrolCenterX;
	private double patrolCenterY;
	private long lastPingTick = -PING_PERIOD;
	private long lastShotTick = -SHOT_INTERVAL;
	private int shotsSincePing = MAX_SHOTS_PER_PING;
	private int patrolIndex;
	private int launchSequence;
	private double[] patrolX = new double[0];
	private double[] patrolY = new double[0];

	@Override
	public String name() {
		return "Luna 6";
	}

	@Override
	public String shortName() {
		return "L6";
	}

	@Override
	public TorpedoController createTorpedoController() {
		return new Luna6Torpedo();
	}

	@Override
	public void onMatchStart(MatchContext context) {
		terrain = context.terrain();
		battleArea = context.config().battleArea();
		track = new SonarTrack(SonarTrack.MotionModel.submarine(context.config().maxSubSpeed()));
		targetDepth = CRUISE_DEPTH;
		lastTargetHeading = 0.0;
		lastTargetSpeed = 0.0;
		lastPingTick = -PING_PERIOD;
		lastShotTick = -SHOT_INTERVAL;
		shotsSincePing = MAX_SHOTS_PER_PING;
		patrolIndex = 0;
		launchSequence = 0;
		buildPatrol(context.config().battleArea(), context.terrain());
	}

	@Override
	public void onMatchEnd(MatchResult result) {
		// No cross-match state is retained.
	}

	@Override
	public void onTick(SubmarineInput input, SubmarineOutput output) {
		SubmarineState state = input.self();
		Pose pose = state.pose();
		Vec3 position = pose.position();
		long tick = input.tick();

		SonarContact threat = strongestTorpedo(input.sonarContacts());
		SonarContact contact = strongestTarget(input.sonarContacts());
		if (contact != null) {
			track.update(position, contact, input.deltaTimeSeconds());
			if (Double.isFinite(contact.estimatedDepth())) {
				targetDepth = Math.clamp(contact.estimatedDepth(), -420.0, SURFACE_LIMIT);
			}
			if (Double.isFinite(contact.estimatedHeading())) {
				lastTargetHeading = contact.estimatedHeading();
			}
			if (Double.isFinite(contact.estimatedSpeed())) {
				lastTargetSpeed = Math.clamp(contact.estimatedSpeed(), 0.0, 18.0);
			}
		}

		SonarTrack.Estimate target = track.estimate()
				.filter(e -> finite(e.x(), e.y()) && e.secondsSinceContact() <= CONTACT_MAX_AGE
						&& e.solutionQuality() >= MIN_NAV_SOLUTION_QUALITY)
				.orElse(null);
		if (target != null) {
			lastTargetHeading = finiteOr(target.estimatedHeading(), lastTargetHeading);
			lastTargetSpeed = Math.clamp(finiteOr(target.estimatedSpeed(), lastTargetSpeed), 0.0, 18.0);
		}

		if (input.activeSonarCooldownTicks() == 0
				&& tick - lastPingTick >= PING_PERIOD
				&& (target == null || target.secondsSinceFix() > 3.0)) {
			output.activeSonarPing();
			lastPingTick = tick;
			shotsSincePing = 0;
		}
		double desiredHeading;
		double desiredDepth = CRUISE_DEPTH;
		double throttle = 0.48;
		String mode = "SEARCH";

		if (dangerousTorpedo(threat, input.groundVelocity())) {
			desiredHeading = evasionHeading(threat.bearing(), position);
			desiredDepth = EVASION_DEPTH;
			throttle = 1.0;
			mode = "EVADE";
		} else if (target != null) {
			double dx = target.x() - position.x();
			double dy = target.y() - position.y();
			double range = Math.hypot(dx, dy);
			double bearing = Math.atan2(dx, dy);
			desiredDepth = Math.clamp(targetDepth - 35.0, -360.0, SURFACE_LIMIT);
			if (range > ATTACK_RANGE * 0.92) {
				desiredHeading = bearing;
				throttle = 0.68;
				mode = "CLOSE";
			} else if (range < MIN_COMFORT_RANGE) {
				desiredHeading = normalize(bearing + Math.PI);
				throttle = 0.72;
				mode = "EXTEND";
			} else {
				desiredHeading = normalize(bearing + Math.PI * 0.5);
				throttle = 0.42;
				mode = "ORBIT";
			}
			publishEstimate(output, target);
			if (range < ATTACK_RANGE && canFire(state, target, tick)) {
				launch(output, position, input.groundVelocity(), target, tick);
			}
		} else {
			Vec3 waypoint = nextWaypoint(position);
			desiredHeading = Math.atan2(waypoint.x() - position.x(), waypoint.y() - position.y())
					+ Math.sin(tick * 0.0025) * 0.28;
			if (position.horizontalDistanceTo(waypoint) < 650.0) {
				patrolIndex = (patrolIndex + 1) % patrolX.length;
			}
		}
		if (!battleArea.contains(position.x(), position.y()) || battleArea.distanceToBoundary(position.x(), position.y()) < 2_200.0) {
			desiredHeading = Math.atan2(patrolCenterX - position.x(), patrolCenterY - position.y());
		}

		desiredHeading = terrainAdjustedHeading(position, desiredHeading, desiredDepth);
		desiredDepth = terrainAdjustedDepth(position, desiredHeading, desiredDepth);
		boolean quietTransit = mode.equals("SEARCH") || mode.equals("ORBIT");
		steer(pose, desiredHeading, desiredDepth, throttle, quietTransit, output);
		String status = target == null ? mode : mode + String.format(Locale.ROOT, " %.1fkm", Math.hypot(target.x() - position.x(), target.y() - position.y()) / 1000.0);
		output.setStatus(status);
	}

	private boolean canFire(SubmarineState state, SonarTrack.Estimate target, long tick) {
		return state.torpedoesRemaining() > 0
				&& tick - lastShotTick >= SHOT_INTERVAL
				&& shotsSincePing < MAX_SHOTS_PER_PING
				&& target.secondsSinceContact() < 6.0
				&& target.secondsSinceFix() < 8.0
				&& target.solutionQuality() >= 0.30;
	}

	private void launch(SubmarineOutput output, Vec3 own, Vec3 ownVelocity, SonarTrack.Estimate target, long tick) {
		double range = Math.hypot(target.x() - own.x(), target.y() - own.y());
		double speed = Math.clamp(lastTargetSpeed, 0.0, 18.0);
		double flight = Math.clamp(range / TORPEDO_SPEED_ESTIMATE, 0.0, 140.0);
		for (int i = 0; i < 3; i++) {
			double px = target.x() + Math.sin(lastTargetHeading) * speed * flight;
			double py = target.y() + Math.cos(lastTargetHeading) * speed * flight;
			flight = Math.clamp(Math.hypot(px - own.x(), py - own.y()) / TORPEDO_SPEED_ESTIMATE, 0.0, 140.0);
		}
		double aimX = target.x() + Math.sin(lastTargetHeading) * speed * flight;
		double aimY = target.y() + Math.cos(lastTargetHeading) * speed * flight;
		double bearing = Math.atan2(aimX - own.x(), aimY - own.y());
		double horizontal = Math.max(1.0, Math.hypot(aimX - own.x(), aimY - own.y()));
		double pitch = Math.clamp(Math.atan2(targetDepth - own.z(), horizontal), -Math.toRadians(16.0), Math.toRadians(16.0));
		double lane = SALVO_LANES[launchSequence % SALVO_LANES.length];
		launchSequence++;
		String mission = String.format(Locale.ROOT, "%.2f,%.2f,%.2f,%.4f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f",
			target.x(), target.y(), targetDepth, lastTargetHeading, speed, own.x(), own.y(), ownVelocity.x(), ownVelocity.y(), lane);
		output.launchTorpedo(new TorpedoLaunchCommand(bearing, pitch, FUSE_RADIUS, mission));
		output.publishFiringSolution(new FiringSolution(target.x(), target.y(), lastTargetHeading, speed, target.solutionQuality()));
		lastShotTick = tick;
		shotsSincePing++;
	}

	private void publishEstimate(SubmarineOutput output, SonarTrack.Estimate target) {
		ContactEstimate telemetry = target.toContactEstimate(1.0, "contact");
		output.publishContactEstimate(telemetry);
	}

	private boolean dangerousTorpedo(SonarContact torpedo, Vec3 ownVelocity) {
		if (torpedo == null || !(torpedo.range() > 0.0) || torpedo.range() > TORPEDO_ALERT_RANGE) return false;
		if (torpedo.range() < 3_800.0) return true;
		double rx = Math.sin(torpedo.bearing()) * torpedo.range();
		double ry = Math.cos(torpedo.bearing()) * torpedo.range();
		double speed = Math.clamp(finiteOr(torpedo.estimatedSpeed(), 0.0), 0.0, 45.0);
		double heading = finiteOr(torpedo.estimatedHeading(), torpedo.bearing() + Math.PI);
		double vx = Math.sin(heading) * speed - ownVelocity.x();
		double vy = Math.cos(heading) * speed - ownVelocity.y();
		double vv = vx * vx + vy * vy;
		if (vv < 1.0) return false;
		double closestTime = Math.clamp(-(rx * vx + ry * vy) / vv, 0.0, 100.0);
		double closest = Math.hypot(rx + vx * closestTime, ry + vy * closestTime);
		return closestTime > 0.0 && closest < 1_150.0;
	}

	private double evasionHeading(double threatBearing, Vec3 position) {
		double left = normalize(threatBearing - Math.PI * 0.5);
		double right = normalize(threatBearing + Math.PI * 0.5);
		return clearanceCost(position, left, EVASION_DEPTH) <= clearanceCost(position, right, EVASION_DEPTH) ? left : right;
	}

	private SonarContact strongestTorpedo(List<SonarContact> contacts) {
		SonarContact best = null;
		for (SonarContact c : contacts) {
			if (c.classification() == SonarContact.Classification.TORPEDO
					&& (best == null || torpedoScore(c) > torpedoScore(best))) {
				best = c;
			}
		}
		return best;
	}

	private SonarContact strongestTarget(List<SonarContact> contacts) {
		SonarContact best = null;
		for (SonarContact c : contacts) {
			if (c.classification() == SonarContact.Classification.TORPEDO
					|| c.classification() == SonarContact.Classification.SURFACE_SHIP) {
				continue;
			}
			if (best == null || targetScore(c) > targetScore(best)) {
				best = c;
			}
		}
		return best;
	}

	private static double targetScore(SonarContact c) {
		double quality = finiteOr(c.solutionQuality(), 0.0);
		double strength = finiteOr(c.signalExcess(), 0.0);
		double active = c.isActive() ? 2.0 : 0.0;
		double classBonus = c.classification() == SonarContact.Classification.SUBMARINE ? 4.0 : 0.0;
		return classBonus + active + quality * 4.0 + Math.clamp(strength, -40.0, 40.0) * 0.03;
	}

	private static double torpedoScore(SonarContact c) {
		return (c.range() > 0.0 ? 10.0 / (50.0 + c.range()) : 0.0)
				+ finiteOr(c.solutionQuality(), 0.0) + Math.max(0.0, finiteOr(c.signalExcess(), 0.0)) * 0.02;
	}

	private Vec3 nextWaypoint(Vec3 position) {
		if (patrolX.length == 0) {
			return new Vec3(position.x() + 1_000.0, position.y(), CRUISE_DEPTH);
		}
		return new Vec3(patrolX[patrolIndex], patrolY[patrolIndex], CRUISE_DEPTH);
	}

	private void buildPatrol(BattleArea area, TerrainMap map) {
		double cx = map.getOriginX() + map.worldWidth() * 0.5;
		double cy = map.getOriginY() + map.worldHeight() * 0.5;
		patrolCenterX = cx;
		patrolCenterY = cy;
		double radius = Math.min(3_000.0, Math.max(1_300.0, area.extent() * 0.20));
		patrolX = new double[] {cx - radius, cx, cx + radius, cx + radius, cx, cx - radius};
		patrolY = new double[] {cy, cy + radius, cy, cy - radius, cy - radius, cy};
		patrolIndex = 0;
	}

	private double terrainAdjustedHeading(Vec3 position, double desired, double desiredDepth) {
		double bestHeading = normalize(desired);
		double bestCost = clearanceCost(position, bestHeading, desiredDepth);
		for (int i = -3; i <= 3; i++) {
			double candidate = normalize(desired + i * Math.toRadians(30.0));
			double cost = clearanceCost(position, candidate, desiredDepth) + Math.abs(i) * 18.0;
			if (cost < bestCost) {
				bestCost = cost;
				bestHeading = candidate;
			}
		}
		return bestHeading;
	}

	private double clearanceCost(Vec3 position, double heading, double desiredDepth) {
		double cost = 0.0;
		for (int distance : TERRAIN_SAMPLES) {
			double x = position.x() + Math.sin(heading) * distance;
			double y = position.y() + Math.cos(heading) * distance;
			double floor = terrain.elevationAt(x, y);
			double clearance = desiredDepth - (floor + FLOOR_CLEARANCE);
			if (clearance < 0.0) {
				cost += 1_000.0 + clearance * clearance * 0.08;
			}
			if (!battleArea.contains(x, y)) {
				cost += 1_500.0 + 0.2 * Math.abs(clearance);
			}
			double boundaryDistance = battleArea.distanceToBoundary(x, y);
			if (Double.isFinite(boundaryDistance) && boundaryDistance < 1_200.0) {
				double deficit = 1_200.0 - boundaryDistance;
				cost += 500.0 + deficit * deficit * 0.02;
			}
		}
		return cost;
	}

	private double terrainAdjustedDepth(Vec3 position, double heading, double desiredDepth) {
		double floor = terrain.elevationAt(position.x(), position.y());
		for (int distance : DEPTH_SAMPLES) {
			double aheadX = position.x() + Math.sin(heading) * distance;
			double aheadY = position.y() + Math.cos(heading) * distance;
			floor = Math.max(floor, terrain.elevationAt(aheadX, aheadY));
		}
		return Math.clamp(Math.max(desiredDepth, floor + FLOOR_CLEARANCE), -420.0, SURFACE_LIMIT);
	}

	private static void steer(Pose pose, double heading, double depth, double throttle, boolean quietTransit, SubmarineOutput output) {
		double error = shortestDelta(pose.heading(), heading);
		output.setRudder(Math.clamp(error / Math.toRadians(32.0), -1.0, 1.0));
		double pitchGoal = Math.clamp(Math.atan2(depth - pose.position().z(), 700.0), -Math.toRadians(12.0), Math.toRadians(12.0));
		output.setSternPlanes(Math.clamp((pitchGoal - pose.pitch()) / Math.toRadians(13.0), -1.0, 1.0));
		output.setThrottle(Math.clamp(throttle, -1.0, 1.0));
		output.setEngineClutch(!quietTransit);
		output.setBallast(0.5);
	}

	private static boolean finite(double... values) {
		for (double value : values) {
			if (!Double.isFinite(value)) return false;
		}
		return true;
	}

	private static double finiteOr(double value, double fallback) {
		return Double.isFinite(value) ? value : fallback;
	}

	private static double normalize(double value) {
		double angle = value % (Math.PI * 2.0);
		return angle < 0.0 ? angle + Math.PI * 2.0 : angle;
	}

	private static double shortestDelta(double from, double to) {
		double diff = normalize(to - from);
		return diff > Math.PI ? diff - Math.PI * 2.0 : diff;
	}
}
