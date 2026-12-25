"""Explicit measured chessboard geometry; defaults preserve the GP100 dataset."""
import json
import math
from pathlib import Path
import numpy as np


DEFAULT_BOARD=dict(inner_columns=11,inner_rows=8,square_m=.006)


def geometry(value=None):
    b=dict(DEFAULT_BOARD if value is None else value)
    cols,rows=b['inner_columns'],b['inner_rows'];square=b['square_m']
    if (type(cols) is not int or type(rows) is not int or not 3<=cols<=30
        or not 3<=rows<=30 or cols*rows>400
        or not isinstance(square,(int,float)) or isinstance(square,bool)
        or not math.isfinite(square) or not .003<=square<=.06):
        raise ValueError('explicit bounded inner-corner counts and measured square size required')
    if b.get('square_columns',cols+1)!=cols+1 or b.get('square_rows',rows+1)!=rows+1:
        raise ValueError('square counts must be inner-corner counts plus one')
    return dict(inner_columns=cols,inner_rows=rows,square_m=float(square))


def load(path=None):
    return geometry(json.loads(Path(path).read_text()) if path else None)


def object_points(board=None):
    b=geometry(board);cols,rows=b['inner_columns'],b['inner_rows']
    obj=np.zeros((cols*rows,3),dtype=np.float64)
    obj[:,:2]=np.mgrid[0:cols,0:rows].T.reshape(-1,2)*b['square_m']
    return obj
