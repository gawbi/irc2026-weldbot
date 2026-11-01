"""Photo-referenced twin LED bars. Coordinates shared by USD/web/MuJoCo.

LED count and physical/photometric dimensions are estimates, not measurements.
"""
import math


def led_positions(light):
    if light.get('type')!='led_strip':
        return [list(light['position_m'])]
    rows,cols=int(light['led_rows']),int(light['led_columns'])
    length,width,thickness=map(float,light['size_m'])
    margin=float(light.get('row_margin_m',.018))
    column_margin=float(light.get('column_margin_m',.009))
    if not 1<=rows<=100 or not 1<=cols<=8 or not 0<2*margin<length or not 0<2*column_margin<width:
        raise ValueError('Invalid LED bar array geometry')
    center=light['position_m'];step=(length-2*margin)/(rows-.5 if cols>1 else max(rows-1,1))
    points=[]
    for row in range(rows):
        for col in range(cols):
            offset=.5*step if light.get('stagger_center_column') and col%2 else 0
            x=center[0]-length/2+margin+row*step+offset
            y=center[1]-width/2+column_margin+col*(width-2*column_margin)/max(cols-1,1)
            z=center[2]-thickness/2-light['chip_size_m'][2]/2
            points.append([x,y,z])
    return points


def geometry(lights):
    from .scene import Box
    result=[]
    for light in lights:
        board=Box(light['name'],light['position_m'],[v/2 for v in light['size_m']],[.58,.61,.65,1])
        board.pbr={'metallic':.6,'roughness':.45}
        result.append(board)
        if light.get('type')!='led_strip':continue
        enabled=light.get('enabled',True)
        for i,position in enumerate(led_positions(light)):
            diode=Box(f"{light['name']}_led_{i:03d}",position,[v/2 for v in light['chip_size_m']],
                      [1,.98,.94,1] if enabled else [.78,.72,.48,1])
            diode.collision=False
            diode.pbr={'metallic':0,'roughness':.7,'emissive':[8,7.84,7.52] if enabled else [0,0,0]}
            result.append(diode)
    return result


def payload(lights):
    return [{**light,'led_positions_m':led_positions(light)} for light in lights]
