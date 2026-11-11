"""Project-local LeRobot action-window query optimization.

Select the requested column before row expansion so HF custom image transforms
do not decode unrelated future images while loading an action chunk. The
original installed LeRobot files are untouched.
"""
import torch


def query_columns(reader,query_indices):
    cache=getattr(reader,'_weldbot_column_views',None)
    if cache is None:
        cache={};reader._weldbot_column_views=cache
    result={}
    for key,indices in query_indices.items():
        if key in reader._meta.video_keys:continue
        relative=indices if reader._absolute_to_relative_idx is None else [reader._absolute_to_relative_idx[i] for i in indices]
        identity=(id(reader.hf_dataset),key)
        if identity not in cache:cache[identity]=reader.hf_dataset.select_columns([key])
        result[key]=torch.stack(cache[identity][relative][key])
    return result


def install():
    from lerobot.datasets.dataset_reader import DatasetReader
    DatasetReader._query_hf_dataset=query_columns
