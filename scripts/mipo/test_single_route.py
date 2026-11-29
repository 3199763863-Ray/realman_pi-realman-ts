import asyncio,json,math,time,yaml
import websockets
async def main():
    start=time.monotonic()
    while True:
        try:
            ws=await websockets.connect("ws://127.0.0.1:8797")
            break
        except OSError:
            assert time.monotonic()-start<35
            await asyncio.sleep(.25)
    try:
        a,b=[yaml.safe_load(open("/tests/"+p))["joint_positions_rad"] for p in ("right_arm_waypoint_1.yaml","right_arm_release_pose.yaml")]
        request={"type":"plan","request_id":"single-route","scene_id":"rm65_waypoint_carry","joints_rad":{"l":[0]*6,"m":[0]*6,"r":list(map(math.radians,[2.53,61.58,86.65,13.55,27.96,-26.14]))},"via":[{"joints_rad":a}],"target":{"joints_rad":b}}
        await ws.send(json.dumps(request))
        result=json.loads(await ws.recv())
        assert result["status"]=="ok",result
        assert result["metrics"]["path_method"]=="single_waypoint_spline"
        assert result["metrics"]["ompl_s"]==0
        assert result["metrics"]["mipo_waypoints"]==3
        route=result["trajectory"]
        for t,target in zip(route["target_times_s"],(a,b)):
            point=next(p for p in route["points"] if p["time_from_start_s"]==t)
            assert max(abs(x-y) for x,y in zip(point["positions"],target))<1e-7
        via=next(p for p in route["points"] if p["time_from_start_s"]==route["target_times_s"][0])
        assert max(abs(v) for v in via["velocities"])>1e-3,"unexpected stop at intermediate waypoint"
        for point in (route["points"][0],route["points"][-1]):
            assert max(abs(v) for v in point["velocities"])<1e-6
        print("PASS single continuous spline, exact waypoint, nonzero via velocity, zero endpoint velocities",result["metrics"])
    finally:
        await ws.close()
asyncio.run(main())
