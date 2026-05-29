/**
 * @file rollinggrid.h
 * @author laosi
 * @brief Class that implements a rolling map,if use 2d that set size.z() = 1
 * @version 1.0
 * @date 2026-05-26
 */
#pragma once

#include <memory>
#include "grid.h"
#include "iostream"
class RollingGrid {
 public:
  RollingGrid(const Eigen::Vector3i& size);
  void Roll(const Eigen::Vector3i& roll_dir);
  void RollHelper(const std::shared_ptr<grid_ns::Grid<int>>& grid_in,
                  const std::shared_ptr<grid_ns::Grid<int>>& grid_out,
                  Eigen::Vector3i roll_dir);
  void GetRolledInIndices(const Eigen::Vector3i& roll_dir);
  int GetFromIdx(int cur_idx, int roll_step, int max_idx);
  void GetIndices(std::vector<int>& indices, Eigen::Vector3i start_idx,
                  Eigen::Vector3i end_idx) const;
  void GetRolledOutIndices(const Eigen::Vector3i& roll_dir,
                           std::vector<int>& rolled_out_indices);
  void GetUpdatedIndices(std::vector<int>& updated_indices) const;
  void GetUpdatedArrayIndices(std::vector<int>& updated_array_indices) const;
  bool InRange(Eigen::Vector3i sub) const ;
  bool InRange(int ind) const; 
  Eigen::Vector3i Ind2Sub(int ind) const;
  int Sub2Ind(Eigen::Vector3i sub) const;
  int GetArrayInd(Eigen::Vector3i sub) const ;
  int GetArrayInd(int ind) const ;
  int GetInd(int array_ind) const;

  ~RollingGrid();

 private:
  Eigen::Vector3i size_;
  std::shared_ptr<grid_ns::Grid<int>> grid0_ = nullptr;  //逻辑地址到物理地址的映射表
  std::shared_ptr<grid_ns::Grid<int>> grid1_ = nullptr;
  std::vector<int> updated_indices_;
  std::vector<int> array_ind_to_ind_;
  bool which_grid_ = true;  //if which_grid_ = true that grid1_is activate
};
