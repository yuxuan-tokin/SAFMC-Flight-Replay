import numpy as np
import pandas as pd
from replay import folder

# Selected flat sections, zero-based. The regression works in the sensor frame.
def fit(i, sensor, cols, rows):
    t = pd.read_csv(folder(i)/'experiment/telemetry.csv')
    t0 = t.loc[t.px4_armed == 1,'esp_send_us'].min()
    z = pd.read_csv(folder(i)/'experiment/tof.csv')
    a = z[(z.sensor == sensor) & (z.read_end_us >= t0-3500000) & (z.read_end_us < t0)]
    def zones(name):
        return a[[f'{name}_{j:02}' for j in range(64)]].to_numpy().reshape(-1,8,8)
    distances = np.where(np.isin(zones('status'), [5,9]), zones('distance_mm'), np.nan)
    depth = np.nanmedian(distances[:,rows,:], axis=(0,1))[cols]
    x = np.tan(np.deg2rad((3.5-np.array(cols))*45/8))
    slope, intercept = np.polyfit(x, 1/depth, 1)
    return np.rad2deg(np.arctan(slope/intercept))

if __name__=='__main__':
    results=[]
    for sensor,cols in [(3,[0,1,2,3]),(5,[1,2,3,4]),(3,[0,1,2,3,4]),(5,[0,1,2,3,4,5])]:
        a,b=[fit(i,sensor,cols,[3,4]) for i in [39,40]]
        results.append([sensor,cols[0],cols[-1],a,b,b-a])
    pd.DataFrame(results,columns='sensor first_col last_col flight39_deg flight40_deg relative_deg'.split()).round(3).to_csv('wall_angles.csv',index=False)
