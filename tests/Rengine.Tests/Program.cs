// Rengine tests - Copyright 2026 EFE STUDIOS
// Licensed under the Apache License, Version 2.0. See LICENSE and NOTICE.
//
// A tiny self-contained test runner: `dotnet run --project tests/Rengine.Tests`.

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using Rengine;
using Rengine.Snow;

static class Program
{
    static int passed, failed;

    static int Main(string[] args)
    {
        Console.OutputEncoding = System.Text.Encoding.UTF8;
        Console.WriteLine(RengineInfo.FullName + " / " + SnowInfo.Name + " " + SnowInfo.Version + " tests");
        Console.WriteLine();

        // --- core
        Run("Vec2 math", Vec2Math);
        Run("RandomX is deterministic", RandomDeterministic);
        Run("Free fall follows gravity", FreeFall);
        Run("Body comes to rest on a height field", RestOnGround);
        Run("Fixed time step accumulator", FixedStep);
        Run("Bodies do not overlap after collision", NoOverlap);
        Run("Stack of balls is stable", StableStack);
        Run("Distance joint keeps length", DistanceJointHolds);
        Run("Joint breaks and fires events", JointBreaks);
        Run("Impact event fires on hard landing", ImpactFires);
        Run("Wind pushes a body", WindPushes);
        Run("One-way platform: land from above, pass from below", OneWayPlatform);
        Run("Moving platform carries a body", PlatformCarries);
        Run("Height field relax conserves material", RelaxConserves);
        Run("Particles land and are removed", ParticlesLand);
        Run("Removing bodies during events is safe", RemoveDuringEvent);
        Run("Modules attach and run in order", ModulesRun);
        Run("Same seed, same simulation", Determinism);
        Run("Credit line names EFE STUDIOS", Credits);

        // --- snow
        Run("WMO codes map to weather", WmoMapping);
        Run("Wind direction maps to screen X", WindDirection);
        Run("Weather blends smoothly", WeatherBlend);
        Run("Snowfall builds a snowpack", SnowfallBuilds);
        Run("Snow melts above freezing, not below", SnowMelts);
        Run("Ledge collects snow and dumps it when moved", LedgeDumps);
        Run("Rolling snowball grows and leaves a track", SnowballGrows);
        Run("Snowball shatters on a hard hit only", SnowballShatters);
        Run("Three stacked balls become a snowman", SnowmanAutoBuild);
        Run("Snowman collapses on a hard hit", SnowmanCollapses);
        Run("Rain flows into the drain", RainDrains);
        Run("Icicles grow near freezing and melt when warm", IciclesGrow);
        Run("Dragging a ball through snow makes it bigger, then it can be thrown", GrabDragThrow);
        Run("Two stacked balls stick together", TwoBallsStick);
        Run("Small three-ball stack reports too small", StackTooSmall);
        Run("Hidden ledge columns let snow through", HiddenColumns);
        Run("Ledge ends taper and spill chunks", LedgeTaper);
        Run("Background flakes never land", BackgroundFlakes);
        Run("Icicles drop when their ledge is dumped", IciclesDropOnDump);
        Run("One-way ledge lets an overlapping body pass", OneWayOverlapPasses);
        Run("Burst snow spreads as a mound, not a spike", ShatterMound);
        Run("Strong wind blows snow into a drift", WindMakesDrift);
        Run("Wind carries a leaf and it settles when calm", LeafBlowsAndSettles);
        Run("Hail bounces, knocks a ball and melts", HailBouncesAndMelts);
        Run("Shovel pushes snow into a pile", ShovelPushesSnow);
        Run("Shovel pushes snow off a ledge end", ShovelOffLedge);
        Run("Full scene runs fast", Performance);

        Console.WriteLine();
        Console.ForegroundColor = failed == 0 ? ConsoleColor.Green : ConsoleColor.Red;
        Console.WriteLine(passed + " passed, " + failed + " failed");
        Console.ResetColor();
        return failed == 0 ? 0 : 1;
    }

    // ------------------------------------------------------------------ runner

    static void Run(string name, Action test)
    {
        try
        {
            test();
            passed++;
            Console.ForegroundColor = ConsoleColor.Green;
            Console.Write("  PASS ");
            Console.ResetColor();
            Console.WriteLine(name);
        }
        catch (Exception e)
        {
            failed++;
            Console.ForegroundColor = ConsoleColor.Red;
            Console.Write("  FAIL ");
            Console.ResetColor();
            Console.WriteLine(name + ": " + e.Message);
            if (!(e is AssertException)) Console.WriteLine(e.StackTrace);
        }
    }

    class AssertException : Exception { public AssertException(string m) : base(m) { } }

    static void True(bool cond, string msg) { if (!cond) throw new AssertException(msg); }

    static void Near(float actual, float expected, float tol, string what)
    {
        if (float.IsNaN(actual) || Math.Abs(actual - expected) > tol)
            throw new AssertException(what + ": expected " + expected + " +/- " + tol + ", got " + actual);
    }

    static void Run(World w, float seconds)
    {
        int n = (int)Math.Round(seconds / w.FixedDt);
        for (int i = 0; i < n; i++) w.Step(w.FixedDt);
    }

    static World GroundWorld(out HeightField ground)
    {
        var w = new World(new Vec2(0, 980));
        ground = w.AddSurface(new HeightField(0, 600, 200, 4));
        return w;
    }

    // ------------------------------------------------------------------ core tests

    static void Vec2Math()
    {
        var a = new Vec2(3, 4);
        Near(a.Length, 5, 1e-5f, "length");
        Near(a.Normalized.Length, 1, 1e-5f, "normalized");
        Near(Vec2.Dot(a, new Vec2(1, 0)), 3, 1e-5f, "dot");
        Near(Vec2.Cross(new Vec2(1, 0), new Vec2(0, 1)), 1, 1e-5f, "cross");
        var r = new Vec2(1, 0).Rotate(RMath.Pi / 2);
        Near(r.X, 0, 1e-5f, "rotate x"); Near(r.Y, 1, 1e-5f, "rotate y");
        Near(new Vec2(10, 0).ClampLength(3).Length, 3, 1e-5f, "clamp");
        True(Vec2.Zero.Normalized == Vec2.Zero, "zero normalizes to zero");
    }

    static void RandomDeterministic()
    {
        var a = new RandomX(42); var b = new RandomX(42);
        for (int i = 0; i < 1000; i++) True(a.NextULong() == b.NextULong(), "same sequence");
        var c = new RandomX(7);
        for (int i = 0; i < 10000; i++)
        {
            float f = c.NextFloat();
            True(f >= 0 && f < 1, "NextFloat in [0,1)");
            int k = c.Range(3, 9);
            True(k >= 3 && k < 9, "Range int");
        }
    }

    static void FreeFall()
    {
        var w = new World(new Vec2(0, 980));
        var b = w.CreateBody(new Vec2(0, 0), 5);
        b.LinearDamping = 0;
        Run(w, 1f);
        // Semi-implicit Euler at 60 Hz overshoots 0.5 g t^2 by about g*t*dt/2.
        Near(b.Position.Y, 490f, 12f, "fallen distance");
        Near(b.Velocity.Y, 980f, 2f, "velocity");
    }

    static void RestOnGround()
    {
        HeightField g;
        var w = GroundWorld(out g);
        var b = w.CreateBody(new Vec2(400, 100), 10);
        Run(w, 3f);
        Near(b.Position.Y, 590f, 1.5f, "rest height");
        True(b.Grounded, "grounded");
        True(b.GroundSurface == g, "ground surface");
        True(b.Velocity.Length < 5f, "at rest, v=" + b.Velocity);
    }

    static void FixedStep()
    {
        var w = new World();
        int steps = 0;
        w.PostStep += (ww, dt) => steps++;
        int ran = w.Update(0.1f); // 6 steps due, max 5
        True(ran == 5, "clamped to MaxStepsPerUpdate, ran " + ran);
        steps = 0;
        for (int i = 0; i < 60; i++) w.Update(1f / 120f);
        True(steps == 30, "half a second at 60 Hz = 30 steps, got " + steps);
        True(w.Alpha >= 0 && w.Alpha < 1, "alpha in range");
    }

    static void NoOverlap()
    {
        HeightField g;
        var w = GroundWorld(out g);
        var a = w.CreateBody(new Vec2(300, 580), 20);
        var b = w.CreateBody(new Vec2(500, 580), 20);
        a.Velocity = new Vec2(300, 0);
        b.Velocity = new Vec2(-300, 0);
        float minDist = float.MaxValue;
        for (int i = 0; i < 120; i++)
        {
            w.Step(1f / 60f);
            minDist = Math.Min(minDist, Vec2.Distance(a.Position, b.Position));
        }
        True(minDist > 40f - 1.5f, "min distance " + minDist);
        True(a.Velocity.X <= 1f && b.Velocity.X >= -1f, "they bounced or stopped");
    }

    static void StableStack()
    {
        HeightField g;
        var w = GroundWorld(out g);
        var bodies = new List<Body>();
        for (int i = 0; i < 6; i++) bodies.Add(w.CreateBody(new Vec2(400, 580 - i * 40), 20));
        Run(w, 4f);
        // A perfectly aligned stack of circles is an unstable equilibrium; it must not explode
        // or sink into the ground.
        foreach (var b in bodies)
        {
            True(b.Position.Y <= 580.5f + 0.01f && b.Position.Y > 0, "body inside world: " + b);
            True(b.Velocity.Length < 600, "no explosion: " + b.Velocity);
        }
    }

    static void DistanceJointHolds()
    {
        var w = new World(new Vec2(0, 980));
        var anchor = w.AddBody(new Body(new Vec2(0, 0), 2, 1, BodyType.Static));
        var bob = w.CreateBody(new Vec2(100, 0), 5);
        w.AddConstraint(new DistanceJoint(anchor, bob, 100));
        float maxErr = 0;
        for (int i = 0; i < 300; i++)
        {
            w.Step(1f / 60f);
            maxErr = Math.Max(maxErr, Math.Abs(Vec2.Distance(anchor.Position, bob.Position) - 100));
        }
        True(maxErr < 1.5f, "pendulum length error " + maxErr);
        True(bob.Position.Y > 50, "pendulum swung down");
    }

    static void JointBreaks()
    {
        var w = new World(new Vec2(0, 0));
        var a = w.CreateBody(new Vec2(0, 0), 5);
        var b = w.CreateBody(new Vec2(0, -20), 5);
        var j = w.AddConstraint(new OffsetJoint(a, b));
        j.Stiffness = 0.3f;
        j.BreakThreshold = 6;
        int local = 0, global = 0;
        j.Broke += c => local++;
        w.ConstraintBroken += c => global++;
        Run(w, 0.5f);
        True(!j.Broken, "holds while calm");
        b.Velocity = new Vec2(3000, 0);
        Run(w, 0.2f);
        True(j.Broken, "broken after hard hit");
        True(local == 1 && global == 1, "events fired once each: " + local + "/" + global);
    }

    static void ImpactFires()
    {
        HeightField g;
        var w = GroundWorld(out g);
        var b = w.CreateBody(new Vec2(400, 100), 10);
        var hits = new List<ImpactInfo>();
        w.Impact += i => hits.Add(i);
        Run(w, 2f);
        True(hits.Count >= 1, "impact fired");
        True(hits[0].Surface == g && hits[0].Body == b, "impact data");
        True(hits[0].Speed > 800, "impact speed " + hits[0].Speed);
        True(hits[0].Normal.Y < -0.9f, "normal points up");
    }

    static void WindPushes()
    {
        var w = new World(new Vec2(0, 0));
        w.AddForceField(new WindField(new Vec2(200, 0)) { Gustiness = 0 });
        var b = w.CreateBody(new Vec2(0, 0), 10, 0.1f);
        Run(w, 3f);
        True(b.Velocity.X > 100 && b.Velocity.X <= 201, "drifts toward wind speed: " + b.Velocity.X);
    }

    static void OneWayPlatform()
    {
        var w = new World(new Vec2(0, 980));
        var p = w.AddSurface(new PlatformSurface(0, 300, 400));
        var falling = w.CreateBody(new Vec2(200, 100), 10);
        var rising = w.CreateBody(new Vec2(100, 500), 10);
        rising.GravityScale = 0;
        rising.Velocity = new Vec2(0, -400);
        rising.LinearDamping = 0;
        Run(w, 1.5f);
        Near(falling.Position.Y, 290f, 1.5f, "landed on platform");
        True(rising.Position.Y < 0, "rising body passed through: " + rising.Position);
    }

    static void PlatformCarries()
    {
        var w = new World(new Vec2(0, 980));
        var p = w.AddSurface(new PlatformSurface(0, 300, 400));
        var b = w.CreateBody(new Vec2(200, 280), 10);
        b.RollWhenGrounded = false; // a sliding crate, not a rolling ball
        Run(w, 0.5f);
        float x0 = b.Position.X;
        for (int i = 0; i < 60; i++)
        {
            p.MoveTo(p.Left + 1f, p.Top, p.Width, 1f / 60f);
            w.Step(1f / 60f);
        }
        True(b.Position.X - x0 > 40f, "carried along: moved " + (b.Position.X - x0));
    }

    static void RelaxConserves()
    {
        var f = new HeightField(0, 100, 50, 4);
        f[25] = 100;
        float before = f.TotalArea;
        for (int i = 0; i < 2000; i++) f.Relax(0.9f, 0.5f);
        Near(f.TotalArea, before, 0.01f, "material conserved");
        float maxStep = 0;
        for (int i = 0; i < f.Count - 1; i++) maxStep = Math.Max(maxStep, Math.Abs(f[i] - f[i + 1]));
        True(maxStep <= 0.9f * 4 + 0.05f, "no slope steeper than repose: " + maxStep);
        True(f[25] < 40, "peak slumped: " + f[25]);

        var open = new HeightField(0, 100, 10, 4) { OpenEdges = true };
        float spilled = 0;
        open.Spilled += (x, a) => spilled += a;
        open[0] = 30;
        for (int i = 0; i < 500; i++) open.Relax(0.9f);
        True(spilled > 0, "open edge spills");
        Near(open.TotalArea + spilled, 30 * 4, 0.05f, "spilled + left = start");
    }

    static void ParticlesLand()
    {
        HeightField g;
        var w = GroundWorld(out g);
        var ps = w.AddModule(new ParticleSystem(100));
        int landed = 0;
        ps.OnLand = (ref Particle p, ISurface s, SurfaceContact c) => { landed++; return true; };
        for (int i = 0; i < 50; i++) ps.Emit(Particle.Create(new Vec2(10 + i * 10, 0), Vec2.Zero, 2));
        True(ps.Count == 50, "emitted");
        Run(w, 2f);
        True(landed == 50 && ps.Count == 0, "all landed: " + landed + ", left " + ps.Count);
    }

    static void RemoveDuringEvent()
    {
        HeightField g;
        var w = GroundWorld(out g);
        var bodies = new List<Body>();
        for (int i = 0; i < 20; i++) bodies.Add(w.CreateBody(new Vec2(20 + i * 30, 100 + i * 5), 8));
        w.Impact += info => { w.RemoveBody(info.Body); w.CreateBody(new Vec2(400, 0), 3); };
        Run(w, 3f);
        True(bodies.All(b => b.Removed), "all original bodies removed");
        True(w.BodyCount > 0, "new bodies were added");
    }

    class OrderModule : RengineModule
    {
        public List<string> Log;
        public string Tag;
        public override string Name => "Order " + Tag;
        public override void PreStep(World w, float dt) => Log.Add(Tag + ".pre");
        public override void PostStep(World w, float dt) => Log.Add(Tag + ".post");
    }

    static void ModulesRun()
    {
        var w = new World();
        var log = new List<string>();
        var a = w.AddModule(new OrderModule { Log = log, Tag = "A" });
        var b = w.AddModule(new OrderModule { Log = log, Tag = "B" });
        True(a.World == w, "attached");
        True(w.GetModule<OrderModule>() == a, "GetModule returns first");
        w.Step(1f / 60f);
        True(string.Join(",", log) == "A.pre,B.pre,A.post,B.post", "order: " + string.Join(",", log));
        w.RemoveModule(a);
        True(a.World == null, "detached");
        True(w.Describe().Contains("Order B") && w.Describe().Contains(RengineInfo.FullName), "describe: " + w.Describe());
    }

    static string Simulate(ulong seed)
    {
        var scene = SnowScene.Create(new RRect(0, 0, 800, 600), 1f, seed);
        scene.Weather.Set(WeatherState.Snowing(2f, -3, 20, 270), true);
        var sb = scene.Snowballs.Create(new Vec2(200, 300), 20);
        sb.Body.Velocity = new Vec2(150, 0);
        Run(scene.World, 12f);
        double shape = 0;
        var cols = scene.Ground.Columns;
        for (int i = 0; i < cols.Length; i++) shape += cols[i] * (i + 1);
        return sb.Body.Position + " " + shape.ToString("R");
    }

    static void Determinism()
    {
        string a = Simulate(99), b = Simulate(99), c = Simulate(100);
        True(a == b, "same seed: " + a + " vs " + b);
        True(a != c, "different seed differs");
    }

    static void Credits()
    {
        True(RengineInfo.Credit.Contains("EFE STUDIOS"), "credit");
        True(SnowInfo.Credit.Contains("EFE STUDIOS"), "snow credit");
        var asm = typeof(World).Assembly;
        var company = asm.GetCustomAttributes(typeof(System.Reflection.AssemblyCompanyAttribute), false)
            .Cast<System.Reflection.AssemblyCompanyAttribute>().FirstOrDefault();
        True(company != null && company.Company == "EFE STUDIOS", "assembly company");
    }

    // ------------------------------------------------------------------ snow tests

    static void WmoMapping()
    {
        var s = WmoWeather.FromCode(71, -2, 5, 0);
        True(s.Snow > 0 && s.Rain == 0 && !s.Thunder, "71 light snow");
        True(WmoWeather.FromCode(75, -2, 5, 0).Snow > WmoWeather.FromCode(73, -2, 5, 0).Snow, "75 heavier than 73");
        True(WmoWeather.FromCode(61, 5, 5, 0).Rain > 0, "61 rain");
        True(WmoWeather.FromCode(95, 15, 5, 0).Thunder, "95 thunder");
        True(WmoWeather.FromCode(0, 15, 5, 0).Snow == 0, "0 clear");
        var bl = WmoWeather.FromCode(73, -5, 50, 0);
        True(bl.Blizzard && bl.Snow > s.Snow * 2 && bl.Description.Contains("blizzard"), "blizzard boost");
    }

    static void WindDirection()
    {
        var west = WmoWeather.FromCode(0, 0, 10, 270); // from the west -> blows east -> +X
        True(west.WindX(1) > 9.9f, "west wind pushes right: " + west.WindX(1));
        var east = WmoWeather.FromCode(0, 0, 10, 90);
        True(east.WindX(1) < -9.9f, "east wind pushes left");
        var north = WmoWeather.FromCode(0, 0, 10, 0);
        Near(north.WindX(1), 0, 1e-3f, "north wind has no X");
    }

    static void WeatherBlend()
    {
        var w = new World();
        var ws = w.AddModule(new WeatherSystem(WeatherState.Clear(-5)));
        ws.BlendSeconds = 2;
        ws.Set(WeatherState.Snowing(2, 3));
        Run(w, 0.5f);
        True(ws.Current.Snow > 0.2f && ws.Current.Snow < 1.8f, "half way: " + ws.Current.Snow);
        Run(w, 20f);
        Near(ws.Current.Snow, 2, 0.01f, "reached target");
        Near(ws.Current.TemperatureC, 3, 0.05f, "temperature");
        True(!ws.Freezing, "3 C is not freezing");
    }

    static void SnowfallBuilds()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 1000, 600));
        scene.Weather.Set(WeatherState.Snowing(2.5f, -4), true);
        Run(scene.World, 20f);
        float area = scene.Ground.TotalArea;
        True(scene.Precipitation.Count > 50, "flakes in the air: " + scene.Precipitation.Count);
        True(area > 500, "snow on the ground: " + area);
        // Snow is spread out, not in one pile.
        int covered = scene.Ground.Columns.Count(h => h > 0.05f);
        True(covered > scene.Ground.Count * 0.8f, "covered columns " + covered + "/" + scene.Ground.Count);
    }

    static void SnowMelts()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 400, 300));
        scene.Ground.Fill(10);
        scene.Weather.Set(WeatherState.Clear(-5), true);
        Run(scene.World, 5f);
        Near(scene.Ground.TotalArea, 10 * scene.Ground.Width, 1f, "no melting at -5 C");
        float melted = 0;
        scene.Snowpack.Melted += (f, a) => melted += a;
        scene.Weather.Set(WeatherState.Clear(8), true);
        Run(scene.World, 5f);
        True(scene.Ground.TotalArea < 1f, "melted at 8 C, left " + scene.Ground.TotalArea);
        True(melted > 3000, "melt event total " + melted);
    }

    static void LedgeDumps()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 1000, 600));
        var ledge = scene.AddLedge(300, 300, 300);
        scene.Weather.Set(WeatherState.Snowing(3f, -4), true);
        Run(scene.World, 20f);
        float onLedge = ledge.TotalArea;
        True(onLedge > 200, "ledge collected snow: " + onLedge);
        float groundBefore = scene.Ground.TotalArea;
        scene.Weather.Set(WeatherState.Clear(-4), true);
        scene.Snowpack.MoveLedge(ledge, 600, 200, 1f / 60f);
        True(ledge.TotalArea < 1f, "ledge emptied: " + ledge.TotalArea);
        Run(scene.World, 3f);
        True(scene.Ground.TotalArea > groundBefore + onLedge * 0.5f, "dumped snow reached the ground");
        // A ball can sit on the ledge and is not pushed up from underneath.
        var under = scene.Snowballs.Create(new Vec2(700, 260), 10);
        Run(scene.World, 2f);
        True(under.Position.Y > 500, "ball below ledge falls past it: " + under.Position);
    }

    static void SnowballGrows()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 1200, 600));
        scene.Ground.Fill(20);
        var sb = scene.Snowballs.Create(new Vec2(100, 570), 10);
        Run(scene.World, 0.5f);
        float r0 = sb.Radius;
        for (int i = 0; i < 120; i++)
        {
            sb.Body.AddForce(new Vec2(sb.Body.Mass * 800, 0));
            scene.World.Step(1f / 60f);
        }
        True(sb.Radius > r0 * 1.3f, "grew from " + r0 + " to " + sb.Radius);
        True(scene.Ground.HeightAt(300) < 19.5f, "left a track: " + scene.Ground.HeightAt(300));
    }

    static void SnowballShatters()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 1000, 800));
        int bursts = 0;
        scene.Snowballs.Shattered += (b, i) => bursts++;
        var soft = scene.Snowballs.Create(new Vec2(200, 760), 15);
        Run(scene.World, 1f);
        True(soft.Alive && bursts == 0, "gentle drop survives");
        var hard = scene.Snowballs.Create(new Vec2(600, -800), 15);
        Run(scene.World, 3f);
        True(!hard.Alive && bursts == 1, "high drop shatters");
        Run(scene.World, 3f);
        True(scene.Ground.TotalArea > RMath.Pi * 15 * 15 * 0.6f, "chunks became snow on the ground: " + scene.Ground.TotalArea);
    }

    static void SnowmanAutoBuild()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 1000, 600));
        Snowman built = null;
        scene.Snowmen.Built += s => built = s;
        var a = scene.Snowballs.Create(new Vec2(500, 600 - 35), 35);
        Run(scene.World, 0.5f);
        var b = scene.Snowballs.Create(new Vec2(500, a.Position.Y - 35 - 26 - 1), 26);
        Run(scene.World, 0.5f);
        var c = scene.Snowballs.Create(new Vec2(500, b.Position.Y - 26 - 19 - 1), 19);
        Run(scene.World, 1.5f);
        True(built != null, "snowman built");
        True(built.Bottom == a && built.Middle == b && built.Head == c, "right order");
        Run(scene.World, 3f);
        True(built.Intact, "stands on its own");
        True(c.Position.Y < b.Position.Y && b.Position.Y < a.Position.Y, "still stacked");
        Near(c.Position.X, a.Position.X, 3f, "upright");
    }

    static void SnowmanCollapses()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 1000, 600));
        var sm = scene.Snowmen.Spawn(scene.Snowballs, new Vec2(500, 600), 34);
        var hat = sm.AddAccessory(sm.Head, new Vec2(0, -20), 6);
        int collapsed = 0;
        sm.Collapsed += s => collapsed++;
        Run(scene.World, 2f);
        True(sm.Intact, "stands");
        // A heavy rock (not a snowball, which would burst on impact) hits the head.
        var rock = scene.World.CreateBody(new Vec2(150, sm.Head.Position.Y), 14, sm.Head.Body.Mass * 6);
        rock.GravityScale = 0;
        rock.Velocity = new Vec2(1500, 0);
        Run(scene.World, 1f);
        True(!sm.Intact && collapsed == 1, "collapsed once");
        True(scene.Snowmen.Snowmen.Count == 0, "builder forgot it");
        True(sm.Head.Body.Group == 0 && hat.Group == 0, "parts collide again");
        Run(scene.World, 3f);
        True(sm.Head.Position.Y > 600 - 80, "head fell down: " + sm.Head.Position);
    }

    static void RainDrains()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 800, 600));
        scene.Water.DrainX = 600;
        scene.Water.Evaporation = 0;
        scene.Weather.Set(WeatherState.Raining(2.2f, 10), true);
        Run(scene.World, 10f);
        True(scene.Water.Drained > 0, "water drained: " + scene.Water.Drained);
        scene.Weather.Set(WeatherState.Clear(10), true);
        Run(scene.World, 1f);
        float left = scene.Water.TotalArea;
        Run(scene.World, 20f);
        True(scene.Water.TotalArea < left * 0.25f + 1, "pooled water flows out: " + left + " -> " + scene.Water.TotalArea);
    }

    static void IciclesGrow()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 1000, 600));
        var ledge = scene.AddLedge(200, 300, 400);
        ledge.Fill(12);
        scene.Weather.Set(WeatherState.Clear(-1), true);
        Run(scene.World, 30f);
        True(scene.Icicles.Icicles.Count > 3, "icicles appeared: " + scene.Icicles.Icicles.Count);
        True(scene.Icicles.Icicles.Max(i => i.Length) > 5, "icicles grew");
        scene.Weather.Set(WeatherState.Clear(10), true);
        Run(scene.World, 40f);
        True(scene.Icicles.Icicles.Count == 0, "icicles gone when warm: " + scene.Icicles.Icicles.Count);
    }

    static void GrabDragThrow()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 1200, 600));
        scene.Ground.Fill(20);
        var sb = scene.Snowballs.Create(new Vec2(100, 560), 8);
        scene.Snowballs.Grab(sb);
        True(sb.Held && sb.Body.Type == BodyType.Kinematic, "held");
        float dt = scene.World.FixedDt;
        for (int i = 0; i < 90; i++)
        {
            scene.Snowballs.DragTo(new Vec2(100 + i * 8, 600), dt); // mouse pressed into the snow
            scene.World.Step(dt);
            float surf = scene.Ground.SurfaceY(sb.Position.X);
            True(sb.Position.Y + sb.Radius <= surf + Math.Min(sb.Radius * 0.12f, 4f) + 1f, "never sinks into the snow: " + sb.Position + " surface " + surf);
        }
        True(sb.Radius > 20, "grew while dragged: " + sb.Radius);
        for (int i = 0; i < 6; i++) { scene.Snowballs.DragTo(new Vec2(820 + i * 20, 400 - i * 20), dt); scene.World.Step(dt); }
        scene.Snowballs.Release();
        True(!sb.Held && sb.Body.Type == BodyType.Dynamic, "released");
        True(sb.Body.Velocity.X > 300 && sb.Body.Velocity.Y < -300, "thrown up and right: " + sb.Body.Velocity);
    }

    static void TwoBallsStick()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 1000, 600));
        var a = scene.Snowballs.Create(new Vec2(500, 570), 30);
        Run(scene.World, 0.5f);
        var b = scene.Snowballs.Create(new Vec2(503, a.Position.Y - 30 - 22 - 2), 22);
        Run(scene.World, 3f);
        True(a.Above != null && b.Below != null && a.BallAbove == b, "stuck together");
        True(b.Position.Y < a.Position.Y - 30, "still on top: " + b.Position);
        True(a.Snowman == null, "two balls are not a snowman");
    }

    static void StackTooSmall()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 1000, 600));
        int small = 0;
        scene.Snowmen.StackTooSmall += (x, y, z) => small++;
        var a = scene.Snowballs.Create(new Vec2(500, 600 - 12), 12);
        Run(scene.World, 0.5f);
        var b = scene.Snowballs.Create(new Vec2(500, a.Position.Y - 12 - 10 - 1), 10);
        Run(scene.World, 0.5f);
        var c = scene.Snowballs.Create(new Vec2(500, b.Position.Y - 10 - 8 - 1), 8);
        Run(scene.World, 1.5f);
        True(small == 1, "reported once: " + small);
        True(scene.Snowmen.Snowmen.Count == 0, "no snowman");
    }

    static void HiddenColumns()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 1000, 600));
        var ledge = scene.AddLedge(200, 300, 400);
        ledge.Hidden = new bool[ledge.Count];
        for (int i = 0; i < ledge.Count / 2; i++) ledge.Hidden[i] = true; // left half covered
        scene.Weather.Set(WeatherState.Snowing(3f, -4), true);
        Run(scene.World, 15f);
        float left = 0, right = 0;
        for (int i = 0; i < ledge.Count; i++) { if (i < ledge.Count / 2) left += ledge[i]; else right += ledge[i]; }
        True(right > 20, "visible half collected snow: " + right);
        True(left < right * 0.1f, "hidden half stayed mostly empty: " + left);
        var ball = scene.Snowballs.Create(new Vec2(250, 250), 10);
        Run(scene.World, 2f);
        True(ball.Position.Y > 500, "ball falls through the hidden part");
    }

    static void LedgeTaper()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 1000, 600));
        var ledge = scene.AddLedge(300, 300, 200);
        int chunks = 0;
        scene.Precipitation.OnSpawn = (ref Particle p) => { if (p.Kind == PrecipitationKind.Chunk) chunks++; };
        ledge.Fill(30);
        scene.World.Step(scene.World.FixedDt);
        True(ledge[0] <= 1.5f + 0.01f && ledge[1] <= 1.5f + 1.9f + 0.01f, "ends are rounded: " + ledge[0] + ", " + ledge[1]);
        True(chunks >= 2, "both ends spilled chunks: " + chunks);
    }

    static void BackgroundFlakes()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 800, 600));
        scene.Precipitation.BackgroundDepth = 1.01f; // every flake is background
        scene.Weather.Set(WeatherState.Snowing(3f, -4), true);
        Run(scene.World, 20f);
        True(scene.Ground.TotalArea < 1f, "background flakes leave no snow: " + scene.Ground.TotalArea);
        True(scene.Precipitation.Count > 20, "but they are falling");
    }

    static void IciclesDropOnDump()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 1000, 600));
        var ledge = scene.AddLedge(200, 300, 400);
        ledge.Fill(12);
        scene.Weather.Set(WeatherState.Clear(-1), true);
        Run(scene.World, 30f);
        int had = scene.Icicles.Icicles.Count;
        True(had > 0, "icicles grew");
        var dropped = new List<Icicle>();
        scene.Icicles.Dropped += i => dropped.Add(i);
        scene.Snowpack.MoveLedge(ledge, 500, 200, 1f / 60f);
        True(dropped.Count == had && scene.Icicles.Icicles.Count == 0, "all dropped: " + dropped.Count + "/" + had);
        True(dropped.All(i => i.Ledge == ledge), "they know their ledge");
    }

    static void OneWayOverlapPasses()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 1000, 600));
        var ledge = scene.AddLedge(200, 300, 400);
        // a ball whose centre is just above the ledge line but which reaches far below it
        var b = new Body(new Vec2(400, 290), 30, 1);
        scene.World.AddBody(b);
        scene.World.Step(1f / 60f);
        True(b.Position.Y > 285 && Math.Abs(b.Velocity.Y) < 200, "not shot up: y=" + b.Position.Y + " vy=" + b.Velocity.Y);
        Run(scene.World, 2f);
        True(b.Position.Y > 400, "fell through: y=" + b.Position.Y);
        // a ball dropped from above still lands on it
        var c = new Body(new Vec2(300, 100), 10, 1);
        scene.World.AddBody(c);
        Run(scene.World, 2f);
        True(Math.Abs(c.Position.Y - (300 - 10)) < 3, "lands from above: y=" + c.Position.Y);
    }

    static void ShatterMound()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 1000, 600));
        scene.Weather.Set(WeatherState.Clear(-5), true);
        scene.Snowballs.DepositFraction = 0.5f;
        var sb = scene.Snowballs.Create(new Vec2(500, 520), 40);
        scene.World.Step(1f / 60f);
        scene.Snowballs.Shatter(sb);
        var g = scene.Snowpack.Ground;
        float peak = 0; int wide = 0;
        for (int i = 0; i < g.Count; i++) { peak = Math.Max(peak, g.Columns[i]); if (g.Columns[i] > 0.5f) wide++; }
        True(peak < 40, "no spike: peak=" + peak);
        True(wide * g.CellWidth > 60, "spread wide: " + wide * g.CellWidth);
    }

    static void WindMakesDrift()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 1000, 600));
        var g = scene.Ground;
        g.Fill(10);
        float before = g.TotalArea;
        scene.Weather.Set(WeatherState.Snowing(0, -8, 70, 270), true);   // from the west: blows right
        scene.Precipitation.AutoSpawn = false;
        scene.Weather.Set(new WeatherState { TemperatureC = -8, WindKmh = 70, WindFromDeg = 270, WmoCode = -1 }, true);
        int puffs = 0;
        for (int i = 0; i < 600; i++)
        {
            scene.World.Step(1f / 60f);
            puffs = Math.Max(puffs, scene.Precipitation.CountOf(PrecipitationKind.Drift));
        }
        float left = g.HeightAt(100), right = g.HeightAt(990);
        True(right > left + 5, "drift piles up downwind: left=" + left + " right=" + right);
        True(Math.Abs(g.TotalArea - before) < before * 0.02f, "snow is kept: " + before + " -> " + g.TotalArea);
        True(puffs > 10, "blowing snow is visible: " + puffs);
    }

    static void LeafBlowsAndSettles()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 1000, 600));
        scene.Precipitation.AutoSpawn = false;
        scene.Weather.Set(new WeatherState { TemperatureC = 2, WindKmh = 40, WindFromDeg = 270, WmoCode = -1 }, true);
        var leaf = scene.WindBlown.Spawn(new Vec2(100, 300), Vec2.Zero, 4f);
        float maxY = 300, minY = 300;
        for (int i = 0; i < 90; i++) { scene.World.Step(1f / 60f); minY = Math.Min(minY, leaf.Position.Y); }
        True(leaf.Body.Velocity.X > 80, "moves with the wind: vx=" + leaf.Body.Velocity.X);
        True(leaf.Position.Y < 560, "floats, does not drop like a stone: y=" + leaf.Position.Y);
        scene.Weather.Set(WeatherState.Clear(2), true);
        Run(scene.World, 8f);
        if (leaf.Alive) maxY = leaf.Position.Y;
        True(leaf.Alive && leaf.Resting, "settles on the ground when calm");
        True(maxY > 580, "lies on the ground: y=" + maxY);
    }

    static void HailBouncesAndMelts()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 1000, 600));
        scene.Precipitation.AutoSpawn = false;
        scene.Weather.Set(WeatherState.Clear(3), true);
        var p = scene.Precipitation;
        bool bounced = false;
        p.SpawnHail(scene.World.Random);
        var h = p[0];
        h.Position = new Vec2(500, 400); h.Velocity = new Vec2(0, 500);
        p[0] = h;
        for (int i = 0; i < 60; i++)
        {
            scene.World.Step(1f / 60f);
            if (p.Count > 0 && p[0].Velocity.Y < -50) bounced = true;
        }
        True(bounced, "hail bounces off the ground");
        Run(scene.World, 6f);
        True(p.CountOf(PrecipitationKind.Hail) == 0, "hail melts away");

        var ball = scene.Snowballs.Create(new Vec2(300, 590 - 20), 20);
        Run(scene.World, 1f);
        int hits = 0;
        p.HailHit += (b, hp) => { if (b == ball.Body) hits++; };
        for (int k = 0; k < 20; k++)
        {
            p.SpawnHail(scene.World.Random);
            var q = p[p.Count - 1];
            q.Position = new Vec2(300 + (k % 5) - 2, 400 - k * 10); q.Velocity = new Vec2(0, 600);
            p[p.Count - 1] = q;
        }
        Run(scene.World, 1.5f);
        True(hits > 0, "hail hits the snowball: " + hits);
        True(ball.Alive, "small hits do not burst it");
    }

    static void ShovelPushesSnow()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 1000, 600));
        scene.Precipitation.AutoSpawn = false;
        var g = scene.Ground;
        g.Fill(20);
        float before = g.TotalArea;
        float y = 600 - 4;   // blade near the bottom: clears almost everything
        for (float x = 200; x < 500; x += 6) scene.Snowpack.Shovel(new Vec2(x, y), new Vec2(x + 6, y));
        True(g.HeightAt(300) <= 4.01f, "path is cleared: " + g.HeightAt(300));
        float peak = 0;
        for (float x = 480; x < 640; x += 4) peak = Math.Max(peak, g.HeightAt(x));
        True(peak > 40, "a pile in front of the shovel: " + peak);
        True(Math.Abs(g.TotalArea - before) < 1f, "snow is kept: " + before + " -> " + g.TotalArea);
    }

    static void ShovelOffLedge()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 1000, 600));
        scene.Precipitation.AutoSpawn = false;
        var ledge = scene.AddLedge(200, 300, 200);
        ledge.Fill(10);
        float released = 0;
        scene.Snowpack.SnowReleased += (f, pos, a) => released += a;
        for (float x = 210; x < 400; x += 8) scene.Snowpack.Shovel(new Vec2(x, 299), new Vec2(x + 8, 299));
        True(ledge.TotalArea < 200 * 1.5f, "ledge cleared: " + ledge.TotalArea);
        True(released > 1000, "snow fell off the end: " + released);
    }

    static void Performance()
    {
        var scene = SnowScene.Create(new RRect(0, 0, 1920, 1080));
        scene.Weather.Set(WeatherState.Snowing(3f, -5, 30, 250), true);
        for (int i = 0; i < 4; i++) scene.AddLedge(100 + i * 450, 300 + i * 80, 380);
        for (int i = 0; i < 40; i++) scene.Snowballs.Create(new Vec2(50 + i * 45, 200 - i * 10), 12 + (i % 5) * 4);
        Run(scene.World, 5f); // warm up
        var sw = Stopwatch.StartNew();
        int steps = 600;
        for (int i = 0; i < steps; i++) scene.World.Step(1f / 60f);
        double ms = sw.Elapsed.TotalMilliseconds / steps;
        Console.WriteLine("        " + ms.ToString("0.000") + " ms per step, " + scene.Precipitation.Count + " particles, " + scene.World.BodyCount + " bodies");
        True(ms < 4.0, "step under 4 ms: " + ms);
    }
}
