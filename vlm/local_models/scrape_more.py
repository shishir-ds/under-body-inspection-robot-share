"""Second scraping round with more specific queries for the weak classes (grease, strut leak, bent arm, broken spring). Adds to the same QUERIES dict,
then runs Commons and Openverse into the same data/scraped/ folders (already-seen photos/queries are skipped). Run: python scrape_more.py [commons|openverse]"""
import sys
import scrape_commons as C
NEW = {
 "grease": ["grease on ball joint", "torn CV boot grease", "CV axle boot torn grease flung", "greasy tie rod end", "wheel bearing grease dirty hub", "grease fitting zerk chassis", "greasy steering rack boot", "u-joint grease driveshaft dirty", "grease leaking CV joint", "greasy lower control arm bushing"],
 "strut_shock_leak": ["shock absorber oil leak", "leaking strut fluid", "blown shock absorber oily", "worn shock absorber leaking", "strut leaking oil on coil spring", "damper leaking fluid car", "failed shock absorber oil", "oily shock absorber body"],
 "bent_strut_arm": ["bent control arm after accident", "bent lower control arm", "bent tie rod", "bent steering knuckle", "collision damaged suspension", "bent strut car", "damaged wishbone car crash", "cracked control arm", "bent trailing arm", "bent suspension after pothole"],
 "broken_spring": ["broken coil spring", "broken coil spring on car", "snapped coil spring", "broken leaf spring truck", "fractured coil spring", "coil spring broke", "rusted broken coil spring", "broken rear spring car"],
}
for k, v in NEW.items(): C.QUERIES[k] = C.QUERIES[k] + [q for q in v if q not in C.QUERIES[k]]
which = sys.argv[1] if len(sys.argv) > 1 else "commons"
sys.argv = [sys.argv[0]] + sys.argv[2:]
if which == "commons": C.main()
else:
    import scrape_openverse as O; O.main()
