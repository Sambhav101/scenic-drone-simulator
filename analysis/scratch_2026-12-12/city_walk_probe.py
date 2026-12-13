import json, random, numpy as np, scenic, time
from drone.scene_io import scene_to_dict
from drone.walk import default_walk_settings, generate_walk, WalkNotFound
from drone.tracking_batch import group_job, job_run_count, LAYOUT_WALK_SETTINGS
job=json.load(open("drone/jobs/tracking_city_base.json"))
sc=scenic.scenarioFromFile("tracking_city_grid.scenic",params={"stepCallback":None})
fails=[]; att=[]; t0=time.time()
for k in range(job_run_count(job)):
    j,n=group_job(job,k); seed=j["base_seed"]+n
    sc=scenic.scenarioFromFile("tracking_city_grid.scenic",params={**j["params"],"stepCallback":None})
    random.seed(seed); np.random.seed(seed); scene,_=sc.generate(maxIterations=20000); d=scene_to_dict(scene)
    st={**default_walk_settings(),**LAYOUT_WALK_SETTINGS["grid"],**job["walk"],"style":scene.params["walkStyle"]}
    try: w=generate_walk(d["obstacles"],d["drone_start"]["position"],float(scene.params["walkSpeed"]),int(scene.params["walkSeed"]),st); att.append(w.attempts)
    except WalkNotFound: fails.append((seed,scene.params["walkStyle"],scene.params["cityLayout"]["districts"]))
print("runs",job_run_count(job),"walk failures",fails,"attempts median",np.median(att),"max",max(att),"secs",round(time.time()-t0))
