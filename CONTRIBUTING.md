# Contribution Guide

## 1. Code Style Guide

The official style guide is the [WebKit Style Guide for C++](https://webkit.org/code-style-guidelines/). Take your time to read the style guide thoroughly. Be aware that the standards do not only include formatting, but also rules e.g. on the naming of variables.

The WebKit style guide is extended as described in the following sections.

### 1.1 File Names

The file names follow strict naming rules. C++ files must use the .hpp / .cpp file endings. Pure C-code must use .h / .c.

| Type | Naming | Other Rules |
|---|---|---|
| **Classes** | **CamelCase**, e.g. SuperClass.hpp | In general there must not be more than one class per file. Only in very few exceptions (small helper classes) it is viable to put these classes together |
| **Methods-only files** | **snake_case**, e.g. math.cpp or pure_c.c | |
| **Applications / Tests** | **snake_case**, e.g. test_app.cpp, my_node_name.cpp | For example ROS node implementation files containing the `int main (int argc, char *argv[])` function with the node initialization ` ros::init(argc, argv, "my_node_name");`|

### 1.2 Comments

All declarations must be documented in Qt-Style manner (see the example below). For more information see the Doxygen [documentation](http://www.doxygen.nl/manual/docblocks.html).

```C++
//!  A test class.
/*!
  A more elaborate class description.
*/
class QTstyle_Test
{
  public:
    //! An enum.
    /*! More detailed enum description. */
    enum TEnum {
                 TVal1, /*!< Enum value TVal1. */
                 TVal2, /*!< Enum value TVal2. */
                 TVal3  /*!< Enum value TVal3. */
               }
         //! Enum pointer.
         /*! Details. */
         *enumPtr,
         //! Enum variable.
         /*! Details. */
         enumVar;

    //! A constructor.
    /*!
      A more elaborate description of the constructor.
    */
    QTstyle_Test();
    //! A destructor.
    /*!
      A more elaborate description of the destructor.
    */
   ~QTstyle_Test();

    //! A normal member taking two arguments and returning an integer value.
    /*!
      \param a an integer argument.
      \param s a constant character pointer.
      \return The test results
      \sa QTstyle_Test(), ~QTstyle_Test(), testMeToo() and publicVar()
    */
    int testMe(int a,const char *s);

    //! A pure virtual member.
    /*!
      \sa testMe()
      \param c1 the first argument.
      \param c2 the second argument.
    */
    virtual void testMeToo(char c1,char c2) = 0;

    //! A public variable.
    /*!
      Details.
    */
    int publicVar;

    //! A function variable.
    /*!
      Details.
    */
    int (*handler)(int a,int b);
};
```

#### Documenting Virtual Methods

Virtual methods must always be documented in the superclasses / interfaces that declare them first. In the subclasses, they are copied and extended if necessary:

  ```
    //! Detailed description for subclass implementation.
    /*!
     * @copydetails Superclass::method()
     * Here you may add additional text, which is added to the superclass' documentation
     */
  ```

#### Adding ToDo's in the Doxygen documentation

To have all ToDo's appropriately listed in the doxygen documentation you have to prefix `FIXME` with a `\`:
```C++
   int a = 5; //! \FIXME: a has to be a double.
```

## 2. Git Guidelines

1. No direct commits to `main`!
1. All branches start from `main` and merge back into `main`. Always use Merge Requests to merge your branch back to `main`! Enter a meaningful description, which reflect the changes made by the merge.
1. To develop a new feature, create a feature branch from `main` and merge back if the feature works (tested on robot!).
1. Follow the seven rules for Git commit messages: [How to write a commit message](https://chris.beams.io/posts/git-commit/)
8. Integrate your changes into the `main` branch via a *rebase*, not a standard *merge*. Afterwards, squash your rebased commits. More information on that can be found [here](https://github.com/edx/edx-platform/wiki/How-to-Rebase-a-Pull-Request). A general workflow might look light that:
    ```bash
    # Get latest main branch.
    git checkout main
    git pull
    # Get latest feature branch.
    git checkout feature/My_Awesom_Feature_Branch
    git pull
    # Find the common merge base of the two branches.
    git merge-base feature/My_Awesom_Feature_Branch main
    # This will print a hash value, called HASH_VALUE in the following, to the console that has to be used in the following.
    git rebase -i HASH_VALUE
    # Text editor will open and print propose something like the following:
    # pick 1fc6c95 do something
    # pick 6b2481b do something else
    # pick dd1475d changed some things
    # pick c619268 fixing typos
    #
    # Change the proposed output so that the commits will be squashed. I.e. replace all but the first "pick" with "squash":
    # pick 1fc6c95 do something
    # squash 6b2481b do something else
    # squash dd1475d changed some things
    # squash c619268 fixing typos
    #
    # Perform the rebase
    git rebase main
    # Push the changes.
    git push origin [feature-branch] --force-with-lease
    ```
See [Atlassian-info](https://www.atlassian.com/git/tutorials/comparing-workflows/gitflow-workflow) and [git-info](https://git-scm.com/book/de/v1/Git-Branching-Branching-Workflows) for details.

## 3 Code Formatting

Read [the page in the Wiki](https://gitlab.lrz.de/AM/m2a/-/wikis/Static%20Code%20Analysis) about automatic code formatting.

Before you create the merge request check whether your package changes follow the code format running the following commands in a row:
```bash
catkin build dual_arm --no-deps --catkin-make-args format # Applies .clang-format
git status # Check if changes were made
catkin build dual_arm --no-deps --catkin-make-args tidy # Applies .clang-tidy
git status # Check if changes were made
catkin build dual_arm --no-deps # Still has to build after changes were made
```

Sometimes `clang-tidy` applies changes that result in build errors. In that case, you can put an exception on lines of code in order to prevent `clang-tidy` to change will the code:
```CPP
int myVariable = 323; // NOLINT
```
