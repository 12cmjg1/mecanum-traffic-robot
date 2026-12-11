import math

GRID = 12
FEATURES = GRID * GRID

def extract_features(img, box):
    x,y,w,h=box
    values=[]
    for row in range(GRID):
        py=max(0,min(img.height()-1,int(y+(row+.5)*h/GRID)))
        for col in range(GRID):
            px=max(0,min(img.width()-1,int(x+(col+.5)*w/GRID)))
            pixel=img.get_pixel(px,py)
            v=pixel if isinstance(pixel,int) else (77*pixel[0]+150*pixel[1]+29*pixel[2])>>8
            values.append(v)
    mean=sum(values)/FEATURES
    deviation=math.sqrt(sum((v-mean)**2 for v in values)/FEATURES)
    scale=max(20.0,deviation)
    return [max(-3.0,min(3.0,(v-mean)/scale)) for v in values]
