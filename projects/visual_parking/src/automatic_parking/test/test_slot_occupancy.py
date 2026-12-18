import numpy as np

from automatic_parking.slot_occupancy import confirm_clusters, slot_clusters


SLOT = [[0,0],[.67,0],[.67,.67],[0,.67]]


def test_sparse_echoes_do_not_become_confirmed_obstacles():
    sparse = [[.20,.20,.10],[.22,.23,.12]]
    assert not slot_clusters(sparse,SLOT)
    assert not slot_clusters([sparse[0]]*20,SLOT)
    assert confirm_clusters([[],[],[],[],[]])['state']=='no_cluster'
    assert confirm_clusters([[],[]])['state']=='inconclusive'


def test_cluster_must_occupy_the_slot_and_recur_in_three_scans():
    box = np.array([[x,y,z] for x in (.25,.28,.31) for y in (.20,.23) for z in (.10,.14)])
    candidate = slot_clusters(box,SLOT)
    assert len(candidate)==1 and candidate[0]['inside_voxels']>=4
    assert not slot_clusters(box+[0,.6,0],SLOT)
    assert not slot_clusters(box+[0,0,1],SLOT)
    different = slot_clusters(box+[.26,.20,0],SLOT)
    assert confirm_clusters([candidate,[],different,[],candidate])['state']=='inconclusive'
    result=confirm_clusters([candidate,[],slot_clusters(box+[.01,0,0],SLOT),[],candidate])
    assert result=={'state':'occupied_candidate','scans':5,'supporting_scans':3}
