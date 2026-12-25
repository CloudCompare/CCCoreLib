// SPDX-License-Identifier: LGPL-2.0-or-later
// Copyright © EDF R&D / TELECOM ParisTech (ENST-TSI)

#pragma once

//Local
#include "CCConst.h"

// System
#include <algorithm>
#include <atomic>
#include <cassert>
#include <memory>
#include <string>
#include <vector>

namespace CCCoreLib
{
	//! A simple scalar field (to be associated to a point cloud)
	/** A monodimensional array of scalar values. It has also specific
		parameters for display purposes.

		It is now using a base offset value of type double, and internally
		stores the values as float to limit the memory consumption.

		Invalid values can be represented by CCCoreLib::NAN_VALUE.
	**/
	class ScalarField : protected std::vector<float>
	{
	public:
		//! Shared pointer type
		using Shared = std::shared_ptr<ScalarField>;

		//! Shortcut to the (protected) std::vector::size() method
		using std::vector<float>::size;
		//! Shortcut to the (protected) std::vector::capacity() method
		using std::vector<float>::capacity;
		//! Shortcut to the (protected) std::vector::reserve() method
		using std::vector<float>::reserve;
		//! Shortcut to the (protected) std::vector::shrink_to_fit() method
		using std::vector<float>::shrink_to_fit;
		//! Shortcut to the (protected) std::vector::empty() method
		using std::vector<float>::empty;

		//! Default constructor
		/** \param name scalar field name
		**/
		CC_CORE_LIB_API explicit ScalarField(const std::string& name = std::string());

		//! Copy constructor
		/** \param sf scalar field to copy
			\warning May throw a std::bad_alloc exception
		**/
		CC_CORE_LIB_API ScalarField(const ScalarField& sf);

		//! Copy operator
		/** \param sf scalar field to copy
			\warning May throw a std::bad_alloc exception
		**/
		CC_CORE_LIB_API ScalarField& operator=(const ScalarField& sf);

		//! Sets scalar field name
		CC_CORE_LIB_API void setName(const std::string& name);

		//! Returns scalar field name
		inline const std::string& getName() const { return m_name; }

		//! Returns the specific NaN value
		static inline ScalarType NaN() { return NAN_VALUE; }

		//! Returns the offset
		inline double getOffset() const { return m_offset; }

		//! Sets the offset
		/** \warning Dangerous. All values inside the vector are relative to the offset!
			\warning Not thread-safe
			\param offset the new offset value
		**/
		inline void setOffset(double offset)
		{
			assert(std::isfinite(offset));

			m_offset = (std::abs(offset) < 100.0 ? 0.0 : offset); // don't use a too small offset, as it can cause numerical accuracy issues
			m_offsetHasBeenSet.store(true, std::memory_order_release); // must be done last (see setValue)
		}

		//! Resets the offset
		inline void resetOffset()
		{
			m_offsetHasBeenSet = false;
			m_offset = 0.0;
		}

		//! Clears the scalar field
		inline void clear()
		{
			std::vector<float>::clear();
			m_offsetHasBeenSet = false;
		}

		//! Computes the mean value (and optionally the variance value) of the scalar field
		/** \param mean a field to store the mean value
			\param variance if not void, the variance will be computed and stored here
		**/
		CC_CORE_LIB_API void computeMeanAndVariance(ScalarType& mean, ScalarType* variance = nullptr) const;

		//! Determines the min and max values
		CC_CORE_LIB_API virtual void computeMinAndMax();

		//! Returns whether a scalar value is valid or not
		static inline bool ValidValue(ScalarType value) { return std::isfinite(value); }

		//! Sets the value as 'invalid' (i.e. CCCoreLib::NAN_VALUE)
		inline void flagValueAsInvalid(std::size_t index) { (*this)[index] = std::numeric_limits<float>::quiet_NaN(); }

		//! Returns the number of valid values in this scalar field
		CC_CORE_LIB_API std::size_t countValidValues() const;

		//! Returns the minimum value
		inline ScalarType getMin() const { return m_offset + m_localMinVal; }
		//! Returns the maximum value
		inline ScalarType getMax() const { return m_offset + m_localMaxVal; }

		//! Fills the array with a particular value
		inline void fill(ScalarType fillValue = 0, bool autoResetOffset = true)
		{
			float fillValueF = 0.0f;
			if (std::isfinite(fillValue))
			{
				if (!m_offsetHasBeenSet || autoResetOffset)
				{
					// if the offset has not been set yet, we use the first finite value by default
					setOffset(fillValue);
				}

				fillValueF = static_cast<float>(fillValue - m_offset);
			}
			else
			{
				// special case: filling with NaN or +/-inf values
				// (it doesn't really give an idea of what the optimal offset is)
				resetOffset();

				fillValueF = static_cast<float>(fillValue); // NaN/-inf/+inf should be maintained
			}

			if (empty())
			{
				resize(capacity(), fillValueF);
			}
			else
			{
				std::fill(begin(), end(), fillValueF);
			}
		}

		//! Inverts all values
		/** \warning The internal offset will be inverted as well
		**/
		inline void invert()
		{
			if (m_offsetHasBeenSet && std::isfinite(m_offset))
			{
				m_offset = -m_offset;
			}

			for (float& fValue : *this)
			{
				fValue = -fValue;
			}
		}

		//! Reserves memory (no exception thrown)
		CC_CORE_LIB_API bool reserveSafe(std::size_t count);
		//! Resizes memory (no exception thrown)
		CC_CORE_LIB_API bool resizeSafe(std::size_t count, bool initNewElements = false, ScalarType valueForNewElements = 0);

		//Shortcuts (for backward compatibility)
		inline ScalarType getValue(std::size_t index) const { return m_offset + (*this)[index]; }

		inline float getLocalValue(std::size_t index) const { return (*this)[index]; }
		inline void setLocalValue(std::size_t index, float value) { (*this)[index] = value; }
		inline const float* getLocalValues() const { return data(); }

		//! Sets the value of a given element
		/** Several threads can call this method at the same time, as long as they set different elements.
		**/
		inline void setValue(std::size_t index, ScalarType value)
		{
			if (m_offsetHasBeenSet.load(std::memory_order_acquire))
			{
				// use the already set offset
				(*this)[index] = static_cast<float>(value - m_offset);
			}
			else if (std::isfinite(value))
			{
				// if the offset has not been set yet, we use the
				// first finite value as offset by default
				initOffset(value);
				(*this)[index] = static_cast<float>(value - m_offset);
			}
			else
			{
				// we can't set an offset
				(*this)[index] = static_cast<float>(value); // NaN/-inf/+inf should be maintained
			}
		}

		inline void addElement(ScalarType value)
		{
			if (m_offsetHasBeenSet)
			{
				// use the already set offset
				push_back(static_cast<float>(value - m_offset));
			}
			else if (std::isfinite(value))
			{
				// if the offset has not been set yet, we use the
				// first finite value as offset by default
				setOffset(value);
				push_back(static_cast<float>(value - m_offset));
			}
			else
			{
				// we can't set an offset
				push_back(static_cast<float>(value)); // NaN/-inf/+inf should be maintained
			}
		}

		inline unsigned currentSize() const { return static_cast<unsigned>(size()); }

		inline void swap(std::size_t i1, std::size_t i2) { std::swap(at(i1), at(i2)); }

		//! Default destructor
		CC_CORE_LIB_API virtual ~ScalarField() = default;

	protected: //members

		//! Scalar field name
		std::string m_name;

	private: //methods

		//! Sets the offset, unless another thread has already done it
		CC_CORE_LIB_API void initOffset(double offset);

	private: //members

		//! Offset value (local to global)
		double m_offset;
		//! Whether the offset has been set or not
		std::atomic<bool> m_offsetHasBeenSet;
		//! Minimum value (local)
		float m_localMinVal;
		//! Maximum value (local)
		float m_localMaxVal;
	};

	inline void ScalarField::computeMinAndMax()
	{
		float localMinVal = 0.0f;
		float localMaxVal = 0.0f;

		bool minMaxInitialized = false;
		for (std::size_t i = 0; i < size(); ++i)
		{
			float val = at(i);
			if (std::isfinite(val))
			{
				if (minMaxInitialized)
				{
					if (val < localMinVal)
						localMinVal = val;
					else if (val > localMaxVal)
						localMaxVal = val;
				}
				else
				{
					//first valid value is used to init min and max
					localMinVal = localMaxVal = val;
					minMaxInitialized = true;
				}
			}
		}

		if (minMaxInitialized)
		{
			m_localMinVal = localMinVal;
			m_localMaxVal = localMaxVal;
		}
		else //particular case: zero valid values
		{
			m_localMinVal = m_localMaxVal = 0.0;
		}
	}
}
