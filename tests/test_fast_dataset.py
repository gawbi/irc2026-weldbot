from types import SimpleNamespace
import torch
from datasets import Dataset
from weldbot.fast_dataset import query_columns


def test_action_query_preserves_order_padding_and_relative_indices_without_image_decode():
    decoded=[]
    def transform(batch):
        if 'unused_image' in batch:decoded.extend(batch['unused_image'])
        return {k:[torch.tensor(x) for x in v] for k,v in batch.items()}
    hf=Dataset.from_dict({'action':[[0.,1.],[2.,3.],[4.,5.]],'unused_image':[10,11,12]}).with_transform(transform)
    reader=SimpleNamespace(hf_dataset=hf,_meta=SimpleNamespace(video_keys=['video']),_absolute_to_relative_idx={100:0,101:1,102:2})
    result=query_columns(reader,{'action':[102,100,102],'video':[100]})
    assert set(result)=={'action'}
    assert torch.equal(result['action'],torch.tensor([[4.,5.],[0.,1.],[4.,5.]]))
    assert decoded==[]
    assert torch.equal(query_columns(reader,{'action':[101]})['action'],torch.tensor([[2.,3.]]))
